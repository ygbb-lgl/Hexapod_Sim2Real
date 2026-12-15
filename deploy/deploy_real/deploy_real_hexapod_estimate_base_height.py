import numpy as np
import time
import csv
import os
from datetime import datetime

from imu_sdk_new.imu_sdk import IMUSDK

from common.command_helper_hexapod import create_zero_cmd,create_damping_cmd

from motor_igh_sdk.deploy_real_el4090_pysoem import RL_Real_PySOEM

from hexapod_tethered_utils.joystick_reader import Gamepad

from hexapod_estimate_utils import HexapodEstimatePolicy, build_observation

from config_hexapod_estimate_base_height import Config, ROOT_DIR


class Controller:
    def __init__(self,config:Config) -> None:
        self.config = config
        self.log_files = []
        self.log_writers = []
        self.log_dir = None
        #self.remote_controller = RemoteController()

        # 手柄（pygame）用于生成 cmd；遥控器仍用于按钮状态机（start/A/select）
        self.gamepad = None
        if Gamepad is not None:
            try:
                self.gamepad = Gamepad()
            except Exception as e:
                self.gamepad = None
                print(f"[gamepad] disabled due to error: {e}")

        self._tension_failed = False
        self._tension_value = 0.0

        self._pitch_failed = False
        self._pitch_value = 0.0

        self.ang_vel_scale = config.ang_vel
        self.dof_pos_scale = config.dof_pos
        self.dof_vel_scale = config.dof_vel
        self.lin_vel_scale = config.lin_vel

        # Policy-side per-joint gains (indexed by policy_idx 0..17)
        self._kp_policy, self._kd_policy = self._build_policy_joint_gains()

        self.policy = HexapodEstimatePolicy(config.policy_path)
        # 预热网络，减少第一次推理的延迟
        self._warm_up()
        
        # 初始化状态和命令
        self.qj = np.zeros(config.num_actions,dtype=np.float32)
        self.dqj = np.zeros(config.num_actions,dtype=np.float32)
        self.action = np.zeros(config.num_actions,dtype=np.float32)
        # Latest estimator output [vx, vy, vz] in the body frame, in m/s.
        self.estimated_lin_vel_body = np.zeros(3, dtype=np.float32)
        self.estimated_base_height = 0.0  # 机身离地高度，单位 m
        self.target_dof_pos = config.default_angles.copy()
        self.obs = np.zeros(config.num_obs,dtype=np.float32)
        self.cmd = np.array([0, 0, 0],dtype=np.float32)
        self.counter = 0

        # Save every run under a stable project-local log root instead of the
        # shell's current working directory.
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        log_root = os.path.join(
            ROOT_DIR, 'motor_logs', 'hexapod'
        )
        self.log_dir = os.path.join(log_root, f'motor_logs_{timestamp}')
        os.makedirs(self.log_dir, exist_ok=True)
        
        # Open 18 CSV files for logging motor data
        for i in range(18):
            motor_id = int(self.config.joint2motor_idx[i])
            filepath = os.path.join(self.log_dir, f'motor_{motor_id:02d}_policy_idx_{i:02d}.csv')
            log_file = open(filepath, 'w', newline='')
            writer = csv.writer(log_file)
            writer.writerow(['time_step', 'counter', 'target_pos', 'actual_pos', 'error', 'action'])
            self.log_files.append(log_file)
            self.log_writers.append(writer)
            print(f'[Logging] Created {filepath}')

        self.robot = RL_Real_PySOEM('enp86s0')
        self.robot_start = self.robot.start()
        if not self.robot_start:
            print("[WARNING] Robot start failed. Will use zero data.")

        self.imu = IMUSDK(port='/dev/ttyUSB_imu', baudrate=921600)
        self.imu_started = self.imu.start()
        if not self.imu_started:
            print("[WARNING] IMU start failed. Will use zero data.")

        
    def __del__(self):
        # Close all log files
        for log_file in getattr(self, "log_files", ()):
            try:
                log_file.close()
            except Exception:
                pass
        log_dir = getattr(self, "log_dir", None)
        if log_dir is not None:
            print(f'[Logging] All log files saved to {log_dir}')

    def _build_policy_joint_gains(self):
        """Build kp/kd arrays aligned with policy joint indices.

        User-defined groups are specified in motor_id space, but the runtime
        buffers are indexed by policy_idx (0..17). We map via
        config.joint2motor_idx.
        """

        group1 = {13, 7, 1, 16, 10, 4}
        group2 = {18, 9, 3, 15, 11, 6}
        group3 = {17, 8, 2, 14, 12, 5}

        kp = np.zeros(18, dtype=np.float32)
        kd = np.zeros(18, dtype=np.float32)

        unknown_motor_ids = []
        for policy_idx in range(18):
            motor_id = int(self.config.joint2motor_idx[policy_idx])
            if motor_id in group1:
                kp[policy_idx] = 100.0
                kd[policy_idx] = 3.0
            elif motor_id in group2:
                kp[policy_idx] = 100.0
                kd[policy_idx] = 3.0
            elif motor_id in group3:
                kp[policy_idx] = 100.0
                kd[policy_idx] = 3.0
            else:
                unknown_motor_ids.append(motor_id)

        if unknown_motor_ids:
            # 不阻塞运行，但提示配置/分组可能不完整
            uniq = sorted(set(unknown_motor_ids))
            print(f"[WARNING] Some motor_ids are not in any gain group: {uniq}")

        return kp, kd

    def _warm_up(self):
        # 在启动电机前检查估计维度，避免误用原来的 9 维足端高度模型。
        obs = np.zeros(self.config.num_obs, dtype=np.float32)
        for _ in range(10):
            self.policy.predict(obs)
        self._get_estimated_state()
        self.policy.reset()
        print('Network has been warmed up.')

    def _get_estimated_state(self):
        estimated_state = self.policy.last_estimate
        if estimated_state is None or estimated_state.shape != (4,):
            raise RuntimeError("Expected 4 estimates [vx, vy, vz, base_height]")
        if not np.isfinite(estimated_state).all():
            raise RuntimeError("Invalid velocity or base height estimate")
        return estimated_state

    def reset_policy_state(self):
        """Clear GRU history and the previous action when starting a policy run."""
        self.policy.reset()
        self.action.fill(0.0)
        self.estimated_lin_vel_body.fill(0.0)
        self.estimated_base_height = 0.0


    # 零力矩模式
    def zero_torque_state(self):
        print("Enter zero torque state.")
        print("Waiting for the Y signal to default pos...")
        while self.gamepad.get_button_y() != 1:
            create_zero_cmd(self.robot)
            time.sleep(self.config.control_dt)

    # 移动到默认位置
    def move_to_default_pos(self):
        print('Moving to default pos.')
        total_time = 2
        num_step = int(total_time / self.config.control_dt)
        default_pos = self.config.default_angles


        init_dof_pos = np.zeros(18,dtype=np.float32)
        # 读取当前 DOF 位置作为起点
        # NOTE: RL_Real_PySOEM buffers are indexed by policy_idx (0..17).
        # SDK internally maps policy_idx -> motor_id and applies direction/offset.
        for i in range(18):
            init_dof_pos[i] = self.robot.motor_state_buffer.position[i]

        for i in range(num_step):
            if self.gamepad.get_button_lb() == 1:
                return False

            alpha = i / num_step
            
            for j in range(18):
                target_pos = default_pos[j]
                q = init_dof_pos[j] * (1 - alpha) + target_pos * alpha
                self.robot.motor_command_buffer.kp[j] = 150.0
                self.robot.motor_command_buffer.kd[j] = 11.0
                self.robot.motor_command_buffer.target_position[j] = q
                self.robot.motor_command_buffer.target_velocity[j] = 0.0
                self.robot.motor_command_buffer.feedforward_torque[j] = 0.0

            time.sleep(self.config.control_dt)

        return True

    # 在默认位置等待，直到按下按钮A
    def default_pos_state(self):
        print("Enter default pos state.")
        print("Waiting for Button A to start policy, or LB for damping...")

        #init_dof_pos = np.zeros(18, dtype=np.float32)
        while True:
            if self.gamepad.get_button_lb() == 1:
                return False
            if self.gamepad.get_button_a() == 1:
                self.reset_policy_state()
                return True

            for i in range(18):
                default_pos = self.config.default_angles[i]
                self.robot.motor_command_buffer.kp[i] = 150.0
                self.robot.motor_command_buffer.kd[i] = 11.0
                self.robot.motor_command_buffer.target_position[i] = default_pos
                self.robot.motor_command_buffer.target_velocity[i] = 0.0
                self.robot.motor_command_buffer.feedforward_torque[i] = 0.0
                # init_dof_pos[i] = self.robot.motor_state_buffer.position[i]
                # print(init_dof_pos[i])
            time.sleep(self.config.control_dt)

    # 打印关节初始位置
    def print_initial_joint_positions(self):
        print("Initial joint positions:")
        for i in range(18):
            motor_id = self.config.joint2motor_idx[i]
            pos = self.robot.motor_state_buffer.position[i]
            print(f"policy_idx {i:02d} (motor_id {motor_id:02d}), Position: {pos:.3f}")

    # 打印imu数据
    def print_imu_data(self):
        for _ in range(10):
            vel = self.imu.get_linear_velocity()
            grav = self.imu.get_gravity_acceleration()
            print(
                f"Vel: [{vel[0]:+7.3f}, {vel[1]:+7.3f}, {vel[2]:+7.3f}] | "
                f"Grav: [{grav[0]:+7.3f}, {grav[1]:+7.3f}, {grav[2]:+7.3f}]",
                flush=True,
            )
            time.sleep(0.1)


    def run(self):
        self.counter += 1
        for i in range(18):
            self.qj[i] = self.robot.motor_state_buffer.position[i]
            self.dqj[i] = self.robot.motor_state_buffer.velocity[i]

        # The estimator replaces integrated IMU linear velocity.
        imu_data = self.imu.get_raw_imu_data()
        grav = self.imu.get_gravity_acceleration()

        if imu_data is None or grav is None:
            # 如果没有 IMU 数据，使用全 0
            ang_vel = np.zeros(3, dtype=np.float32)
            gravity_orientation = np.array([0.0, 0.0, -1.0], dtype=np.float32)  # 假设重力向下
        else:
            ang_vel = np.asarray(
                [imu_data['gyro_x'], imu_data['gyro_y'], imu_data['gyro_z']], dtype=np.float32
            )
            gravity_orientation = np.asarray(grav, dtype=np.float32)

            # Match sim2sim convention: gravity is a unit vector in body frame.
            g_norm = float(np.linalg.norm(gravity_orientation))
            if g_norm > 1e-6:
                gravity_orientation = gravity_orientation / g_norm


        cmd = self.gamepad.get_command()
        
        self.cmd[0] = np.float32(cmd[0])
        self.cmd[1] = np.float32(cmd[1])
        self.cmd[2] = np.float32(cmd[2])

        qj_obs = self.qj.copy()
        qj_obs = qj_obs - self.config.default_angles
        dqj_obs = self.dqj.copy()
        dqj_obs = dqj_obs 

        # 63 values in training order; the GRU consumes the first 60.
        self.obs[:] = build_observation(
            ang_vel * self.ang_vel_scale,
            gravity_orientation,
            qj_obs * self.dof_pos_scale,
            dqj_obs * self.dof_vel_scale,
            self.action,
            self.cmd * self.config.command_scale,
        )
        self.action = self.policy.predict(self.obs)
        estimated_state = self._get_estimated_state()
        self.estimated_lin_vel_body[:] = estimated_state[:3]
        self.estimated_base_height = float(estimated_state[3])
        vx, vy, vz = self.estimated_lin_vel_body
        # print(
        #     f"[Estimated velocity | body | m/s] "
        #     f"vx={vx:+.4f}, vy={vy:+.4f}, vz={vz:+.4f} | "
        #     f"base_height={self.estimated_base_height:.4f} m",
        #     flush=True,
        # )

        # action clip -1 1
        self.action = np.clip(self.action, -10.0, 10.0)

        target_dof_pos = self.config.default_angles + self.action[0:18] * self.config.action_scale
        # target_dof_pos = self.config.default_angles

        for i in range(18):
            q = target_dof_pos[i]
            # motor_id = int(self.config.joint2motor_idx[i])
            
            # Read actual motor position
            actual_pos = self.robot.motor_state_buffer.position[i]
            error = actual_pos - q

            # Add feedforward torque for Group2 joints with correct sign
            # Sign depends on motor_direction to ensure torque assists motion
            # group2_motor_ids = {18, 9, 3, 15, 11, 6}
            # if motor_id in group2_motor_ids:
            #     # Get motor direction (+1 or -1)
            #     motor_dir = self.config.motor_directions[i]
            #     # Apply feedforward in the direction that assists gravity compensation
            #     # If motor_dir is -1, we need to flip the sign
            #     feedforward_torque = 1.5 * motor_dir
            # else:
            #     feedforward_torque = 0.0

            # Log to CSV
            self.log_writers[i].writerow([
                self.counter * self.config.control_dt,  # time_step
                self.counter,                            # counter
                f'{q:.6f}',                              # target_pos
                f'{actual_pos:.6f}',                     # actual_pos
                f'{error:.6f}',                          # error
                f'{self.action[i]:.6f}'                  # action
            ])

            self.robot.motor_command_buffer.kp[i] = float(self._kp_policy[i])
            self.robot.motor_command_buffer.kd[i] = float(self._kd_policy[i])
            self.robot.motor_command_buffer.target_position[i] = q
            self.robot.motor_command_buffer.target_velocity[i] = 0.0
            self.robot.motor_command_buffer.feedforward_torque[i] = 0.0


            # motor_id 仅用于对照打印
            # motor_id = self.config.joint2motor_idx[i]
            # print(f"policy_idx: [{i}] | motor_id: [{motor_id}] | q: [{q}]")
            #print(f"Vel: [{vel[0]:6.3f}, {vel[1]:6.3f}, {vel[2]:6.3f}] | Grav: [{grav[0]:6.3f}, {grav[1]:6.3f}, {grav[2]:6.3f}]")
            

        time.sleep(self.config.control_dt)


if __name__ == "__main__":
    config_path = (
        f"{ROOT_DIR}/deploy/deploy_real/configs/hexapod_estimate_base_height.yaml")
    config = Config(config_path)
    if not config.policy_path:
        raise ValueError("Set policy_path in hexapod_estimate_base_height.yaml")
    config.policy_path = os.path.abspath(os.path.expanduser(config.policy_path))
    if not os.path.isfile(config.policy_path):
        raise FileNotFoundError(f"MJLab checkpoint not found: {config.policy_path}")

    controller = Controller(config)

    time.sleep(1) # 等待系统稳定
    controller.print_initial_joint_positions()
    controller.print_imu_data()

    controller.zero_torque_state()
    enter_policy = controller.move_to_default_pos()
    if enter_policy:
        enter_policy = controller.default_pos_state()

    if enter_policy:
        print("Start main control loop. Press LB to exit.")

        while True:
            try:
                # 先处理安全按键，避免按下 LB/Y 后再多执行一次策略。
                if controller.gamepad.get_button_lb() == 1:
                    break

                if controller.gamepad.get_button_y() == 1:
                    if not controller.move_to_default_pos():
                        break
                    # 进入默认位置保持状态，A 恢复策略，LB 进入阻尼。
                    if not controller.default_pos_state():
                        break
                    continue

                controller.run()

            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"[ERROR] Policy loop failed, entering damping mode: {e}")
                break


    if getattr(controller, "gamepad", None) is not None:
        try:
            controller.gamepad.stop()
        except Exception:
            pass

    print("Entering damping mode to lower the robot safely. Press Ctrl+C to exit completely.")
    # Keep sending damping command continuously to keep the robot in damping mode
    try:
        while True:
            create_damping_cmd(controller.robot)
            time.sleep(config.control_dt)
    except KeyboardInterrupt:
        pass
        
    print('Exit')
