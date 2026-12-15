import numpy as np
import time
import csv
import os
from datetime import datetime

from imu_sdk_deta40.imu_sdk import IMUSDK

from common.command_helper_hexapod import create_zero_cmd,create_damping_cmd,create_zero_velocity_cmd

from hexapod_tethered_utils.tension_speed_controller import TensionSpeedController,TensionSpeedControllerConfig

from motor_igh_sdk.deploy_real_el4090_pysoem_spool_speed import RL_Real_PySOEM_WithSpoolSpeed


from hexapod_tethered_utils.joystick_reader import Gamepad

from hexapod_tethered_utils.cable_tension_sensor import CableTensionSensor
from hexapod_tethered_utils.cable_end_pitch_sensor import CableEndPitchSensor
from hexapod_tethered_utils.cable_arm_yaw_sensor import CableArmYawSensor

from hexapod_tethered_estimate_utils import (
    HexapodTetheredEstimatePolicy,
    build_observation,
    tether_direction_from_yaw_pitch,
)

import config_hexapod_tethered_estimate

from config_hexapod_tethered_estimate import Config


# 记录数据
class TensionTrainingCsvLogger:
    """Write causally indexed rows consumed by ``pre_tension.py``.

    Timing of every row k is intentionally explicit:
      * ``force_raw_n`` and robot state are observed at t_k;
      * ``motor_speed_command_prev_rpm`` was executed before t_k (u_{k-1});
      * ``motor_speed_command_rpm`` is computed after that observation (u_k).

    The predictor uses the 18 measured joint positions and velocities directly;
    no foot position or foot velocity columns are recorded.

    This script currently runs at Config.control_dt=0.02 s (50 Hz), so these
    rows describe the actual 50 Hz loop, not an invented 250 Hz stream.
    Sensor filtering should happen inside the sensor driver if needed; this
    logger records the values returned to the control loop.
    """

    def __init__(self, directory: str, trajectory_id: str, control_dt: float,
                 flush_every_n: int = 50) -> None:
        os.makedirs(directory, exist_ok=True)
        self.path = os.path.join(directory, f"{trajectory_id}.csv")
        self.trajectory_id = trajectory_id
        self.control_dt = float(control_dt)
        
        self.flush_every_n = max(int(flush_every_n), 1)
        self._rows = 0
        self._file = open(self.path, "w", newline="", buffering=1024 * 1024)
        sudo_uid = os.environ.get("SUDO_UID")
        sudo_gid = os.environ.get("SUDO_GID")
        if sudo_uid is not None and sudo_gid is not None:
            try:
                os.chown(directory, int(sudo_uid), int(sudo_gid))
                os.chown(self.path, int(sudo_uid), int(sudo_gid))
            except (OSError, ValueError) as exc:
                print(f"[PreTensionCSV][WARN] cannot restore log ownership: {exc}")
        self._fieldnames = self._make_fieldnames()
        # 写入表头
        self._writer = csv.DictWriter(self._file, fieldnames=self._fieldnames)
        self._writer.writeheader()
        print(f"[PreTensionCSV] logging enabled: {self.path}")

    @staticmethod
    def _names(prefix: str, size: int):
        return [f"{prefix}_{i}" for i in range(size)]

    # 创建列名（表头名字，scalar是标量，vector是向量）
    @classmethod
    def _make_fieldnames(cls):
        scalar = [
            "timestamp_ns", "trajectory_id", "sample_index", "control_dt_s",
            "force_raw_n", "torque_actual_nm",
            "torque_command_prev_nm", "torque_command_issued_nm",
            "motor_speed_command_prev_rpm", "motor_speed_command_rpm",
            "motor_speed_actual_rpm",
            "motor_position_rad", "force_reference_n",
            "imu_valid", "tension_sensor_valid",
            "saturation_flag", "emergency_flag", "data_valid_flag",
        ]
        vectors = []
        for name, size in (
            ("velocity_command", 3), ("policy_action", 18),
            ("joint_position", 18), ("joint_velocity", 18),
            ("body_gravity_vector", 3), ("body_angular_velocity", 3),
            ("body_linear_velocity", 3),
            ("body_linear_acceleration", 3),
        ):
            vectors.extend(cls._names(name, size))
        return scalar + vectors

    @staticmethod
    def _put_vector(row, prefix: str, value, size: int) -> None:
        array = np.asarray(value, dtype=np.float64).reshape(-1)
        if array.size != size:
            raise ValueError(f"{prefix} must contain {size} values, got {array.size}")
        for i, item in enumerate(array):
            row[f"{prefix}_{i}"] = float(item)

    def write(self, *, timestamp_ns: int, force_raw_n: float,
              torque_actual_nm: float, torque_command_prev_nm: float,
              torque_command_issued_nm: float, motor_position_rad: float,
              motor_speed_command_prev_rpm: float, motor_speed_command_rpm: float,
              motor_speed_actual_rpm: float,
              force_reference_n: float, velocity_command, policy_action,
              joint_position, joint_velocity, body_gravity_vector,
              body_angular_velocity, body_linear_velocity,
              body_linear_acceleration,
              imu_valid: bool, tension_sensor_valid: bool,
              saturation_flag: bool, emergency_flag: bool = False) -> None:
        q = np.asarray(joint_position, dtype=np.float32).reshape(18)
        # The policy is evaluated on every invocation of run(), so there is no
        # hidden 250 Hz substep in this particular script.
        row = {
            "timestamp_ns": int(timestamp_ns), "trajectory_id": self.trajectory_id,
            "sample_index": self._rows, "control_dt_s": self.control_dt,
            "force_raw_n": float(force_raw_n),
            "torque_actual_nm": float(torque_actual_nm),
            "torque_command_prev_nm": float(torque_command_prev_nm),
            "torque_command_issued_nm": float(torque_command_issued_nm),
            "motor_speed_command_prev_rpm": float(motor_speed_command_prev_rpm),
            "motor_speed_command_rpm": float(motor_speed_command_rpm),
            "motor_speed_actual_rpm": float(motor_speed_actual_rpm),
            "motor_position_rad": float(motor_position_rad),
            "force_reference_n": float(force_reference_n),
            # 记录数值是否有效，没啥用
            "imu_valid": int(imu_valid),
            "tension_sensor_valid": int(tension_sensor_valid),
            "saturation_flag": int(saturation_flag),
            "emergency_flag": int(emergency_flag),
            "data_valid_flag": int(imu_valid and tension_sensor_valid),
        }
        self._put_vector(row, "velocity_command", velocity_command, 3)
        self._put_vector(row, "policy_action", policy_action, 18)
        self._put_vector(row, "joint_position", q, 18)
        self._put_vector(row, "joint_velocity", joint_velocity, 18)
        self._put_vector(row, "body_gravity_vector", body_gravity_vector, 3)
        self._put_vector(row, "body_angular_velocity", body_angular_velocity, 3)
        self._put_vector(row, "body_linear_velocity", body_linear_velocity, 3)
        self._put_vector(row, "body_linear_acceleration",
                         body_linear_acceleration, 3)
        # 写入数据
        self._writer.writerow(row)
        self._rows += 1
        if self._rows % self.flush_every_n == 0:
            self._file.flush()

    def start_new_trajectory(self, trajectory_id: str) -> None:
        """Mark a new trajectory segment while keeping one physical CSV."""
        if self._file is not None:
            self._file.flush()
        self.trajectory_id = trajectory_id
        self._rows = 0

    def close(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None


class Controller:
    def __init__(self,config:Config) -> None:
        self.config = config
        #self.remote_controller = RemoteController()

        # 手柄（pygame）用于生成 cmd；遥控器仍用于按钮状态机（start/A/select）
        self.gamepad = None
        if Gamepad is not None:
            try:
                self.gamepad = Gamepad()
            except Exception as e:
                self.gamepad = None
                print(f"[gamepad] disabled due to error: {e}")

        self.ang_vel_scale = config.ang_vel
        self.dof_pos_scale = config.dof_pos
        self.dof_vel_scale = config.dof_vel
        self.lin_vel_scale = config.lin_vel

        # Policy-side per-joint gains (indexed by policy_idx 0..17)
        self._kp_policy, self._kd_policy = self._build_policy_joint_gains()

        self.policy = HexapodTetheredEstimatePolicy(
            config.policy_path,
            device=config.policy_device,
            action_clip=config.policy_action_clip,
        )
        # 预热网络，减少第一次推理的延迟
        self._warm_up()
        
        # 初始化状态和命令
        self.qj = np.zeros(config.num_leggeds_actions,dtype=np.float32)
        self.dqj = np.zeros(config.num_leggeds_actions,dtype=np.float32)
        self.spool_q = np.zeros(1, dtype=np.float32)
        self.action = np.zeros(config.num_actions,dtype=np.float32)
        self.estimated_lin_vel_body = np.zeros(3, dtype=np.float32)
        # Previous policy-generated tension reference used by the next observation.
        self.target_tension = np.float32(0.0)
        self.target_dof_pos = config.default_angles.copy()
        self.obs = np.zeros(config.num_obs,dtype=np.float32)
        self.cmd = np.array([0, 0, 0],dtype=np.float32)
        self.counter = 0
        # Schedule observation start times, rather than sleeping at the end of
        # run().  End-of-cycle sleeping does not account for work performed by
        # the outer button/state loop and produced ~22 ms periods for a 20 ms
        # configuration.
        self._control_period_ns = int(round(float(config.control_dt) * 1e9))
        if self._control_period_ns <= 0:
            raise ValueError(f"control_dt must be positive, got {config.control_dt}")
        timing_tolerance = 0.35
        self._timing_min_dt_ns = int(
            round(self._control_period_ns * (1.0 - timing_tolerance))
        )
        self._timing_max_dt_ns = int(
            round(self._control_period_ns * (1.0 + timing_tolerance))
        )
        self._next_cycle_start_ns = None
        self._last_observation_timestamp_ns = None
        self._timing_interval_count = 0
        self._timing_violation_count = 0
        self._timing_max_dt_ns = 0
        self._compute_overrun_count = 0
        self._max_compute_time_ns = 0
        self.timing_warning_message = None
        self._timing_warning_sequence = 0
        self._timing_warning_reported_sequence = 0

        # Keep each script and each process invocation in its own log directory.
        self.script_name = os.path.splitext(os.path.basename(__file__))[0]
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        script_dir = os.path.dirname(os.path.abspath(__file__))
        self.log_dir = os.path.join(
            script_dir,
            "data_logs",
            self.script_name,
            f"{self.script_name}_{timestamp}",
        )
        os.makedirs(self.log_dir, exist_ok=True)

        # This comprehensive CSV is the only data file created for this run.
        self.trajectory_id = f"{self.script_name}_trajectory_{timestamp}"
        self.pre_tension_logger = TensionTrainingCsvLogger(
            directory=self.log_dir,
            trajectory_id=self.trajectory_id,
            control_dt=float(self.config.control_dt),
            flush_every_n=50,
        )
        # This is u_{k-1} at the next call to run().  It is deliberately not
        # overwritten until the complete pre-action row has been written.
        self._previous_spool_speed_command_rpm = 0.0

        # 电机初始化 EtherCAT（单 Master）：18 关节 PD + 额外 spool 速度电机 motor_id=19 (slave_idx=3, passage=1)
        # 这里的 'enp86s0' 就是网口名；如果你要换网口，改成你的实际 NIC。
        # Spool (cable) motor is fixed in this project:
        # motor_id=19 on slave_idx=3 passage=1, direction=+1.
        self.robot = RL_Real_PySOEM_WithSpoolSpeed('enp86s0')
        self.robot_start = self.robot.start()
        if not self.robot_start:
            print("[WARNING] Robot start failed. Will use zero data.")

        # Tension -> spool speed controller (pure numeric inputs, no sensor IO inside)
        self.tension_speed_controller = TensionSpeedController(
            TensionSpeedControllerConfig(
			speed_sign=float(self.config.tsc_speed_sign),
			k_p_forward_rpm_per_unit=float(self.config.tsc_k_p_forward_rpm_per_unit),
			k_p_backward_rpm_per_unit=float(self.config.tsc_k_p_backward_rpm_per_unit),
			k_d_forward_rpm_per_unit=float(self.config.tsc_k_d_forward_rpm_per_unit),
			k_d_backward_rpm_per_unit=float(self.config.tsc_k_d_backward_rpm_per_unit),
			k_i_forward_rpm_per_unit=float(self.config.tsc_k_i_forward_rpm_per_unit),
			k_i_backward_rpm_per_unit=float(self.config.tsc_k_i_backward_rpm_per_unit),
			ff_enabled=bool(self.config.tsc_ff_enabled),
			ff_radius_m=float(self.config.tsc_ff_radius_m),
			tension_deadband=float(self.config.tsc_tension_deadband),
			tension_lpf_alpha=float(self.config.tsc_tension_lpf_alpha),
            Kff_forward=float(self.config.tsc_Kff_forward),
            Kff_backward=float(self.config.tsc_Kff_backward),
			speed_limit_rpm=float(self.config.tsc_speed_limit_rpm),
			speed_deadband_rpm=float(self.config.tsc_speed_deadband_rpm),
            )
        )

        # imu init
        self.imu = IMUSDK(port='/dev/ttyUSB_imu', baudrate=921600)
        self.imu_started = self.imu.start()
        if not self.imu_started:
            print("[WARNING] IMU start failed. Will use zero data.")

        # 六位力传感器初始化 RS232
        self.tension_sensor = CableTensionSensor(port='/dev/ttyUSB_cable_tension', baudrate=115200)
        self.tension_started = self.tension_sensor.start()
        if not self.tension_started:
            print("[WARNING] Tension sensor start failed. Will use zero data.")
        
        # 末端绝对角度传感器初始化 RS485
        self.pitch_sensor = CableEndPitchSensor(port='/dev/ttyUSB_pitch', baudrate=115200)
        self.pitch_started = self.pitch_sensor.start()
        if not self.pitch_started:
            print("[WARNING] Pitch sensor start failed. Will use zero data.")

        # 磁栅编码器初始化 RS485
        self.yaw_sensor = CableArmYawSensor(port='/dev/ttyUSB_yaw', baudrate=115200)
        self.yaw_started = self.yaw_sensor.start()
        if not self.yaw_started:
            print("[WARNING] Yaw sensor start failed. Will use zero data.")

    def __del__(self):
        if getattr(self, "pre_tension_logger", None) is not None:
            try:
                self.pre_tension_logger.close()
            except Exception:
                pass
        log_dir = getattr(self, "log_dir", None)
        if log_dir is not None:
            print(f'[Logging] CSV file saved to {log_dir}')

    def _wait_for_control_tick(self) -> int:
        """Wait until the next 50 Hz observation time and update timing QA."""
        if self._next_cycle_start_ns is not None:
            remaining_ns = self._next_cycle_start_ns - time.monotonic_ns()
            if remaining_ns > 0:
                time.sleep(remaining_ns * 1e-9)

        timestamp_ns = time.monotonic_ns()
        # Reschedule from the actual wake-up time.  If a device call overruns,
        # this avoids a rapid catch-up burst and restores one stable period
        # before the next observation.
        self._next_cycle_start_ns = timestamp_ns + self._control_period_ns

        previous_ns = self._last_observation_timestamp_ns
        if previous_ns is not None:
            dt_ns = timestamp_ns - previous_ns
            self._timing_interval_count += 1
            self._timing_max_dt_ns = max(self._timing_max_dt_ns, dt_ns)
            timing_violation = not (
                self._timing_min_dt_ns <= dt_ns <= self._timing_max_dt_ns
            )
            if timing_violation:
                self._timing_violation_count += 1
                self.timing_warning_message = (
                    f"interval {dt_ns * 1e-6:.3f} ms outside "
                    f"[{self._timing_min_dt_ns * 1e-6:.1f}, "
                    f"{self._timing_max_dt_ns * 1e-6:.1f}] ms"
                )
                self._timing_warning_sequence += 1
        self._last_observation_timestamp_ns = timestamp_ns
        return timestamp_ns

    def print_timing_summary(self) -> None:
        intervals = self._timing_interval_count
        violations = self._timing_violation_count
        violation_rate = 100.0 * violations / max(intervals, 1)
        max_dt_ms = self._timing_max_dt_ns * 1e-6 if intervals else 0.0
        max_compute_ms = self._max_compute_time_ns * 1e-6
        print(
            "[Timing] "
            f"intervals={intervals}, violations={violations} "
            f"({violation_rate:.3f}%), allowed="
            f"[{self._timing_min_dt_ns * 1e-6:.1f}, "
            f"{self._timing_max_dt_ns * 1e-6:.1f}] ms, "
            f"max_dt={max_dt_ms:.3f} ms, "
            f"compute_overruns={self._compute_overrun_count}, "
            f"max_compute={max_compute_ms:.3f} ms"
        )

    def start_new_training_trajectory(self) -> None:
        """Start a new trajectory segment in the current run CSV."""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.trajectory_id = f"{self.script_name}_trajectory_{timestamp}"
        self.pre_tension_logger.start_new_trajectory(self.trajectory_id)
        # The spool is explicitly zeroed before this method is called.
        self._previous_spool_speed_command_rpm = 0.0
        self.target_tension = np.float32(0.0)
        self._next_cycle_start_ns = None
        self._last_observation_timestamp_ns = None
        self.timing_warning_message = None
        self._timing_warning_sequence = 0
        self._timing_warning_reported_sequence = 0
        print(f"[PreTensionCSV] new trajectory after pause: {self.trajectory_id}")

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
        self.policy.warm_up()
        print('Network has been warmed up.')

    def reset_policy_state(self):
        """Clear GRU history and last-action state before a policy run."""
        self.policy.reset()
        self.action.fill(0.0)
        self.estimated_lin_vel_body.fill(0.0)
        self.target_tension = np.float32(0.0)


    # 零力矩模式
    def zero_torque_state(self):
        print("Enter zero torque state.")
        print("Waiting for the Y signal to default pos...")
        if self.gamepad is None:
            raise RuntimeError("Gamepad is not available; cannot enter zero_torque_state")

        while self.gamepad.get_button_y() != 1:
            create_zero_cmd(self.robot)
            # 零速度
            create_zero_velocity_cmd(self.robot)
            time.sleep(self.config.control_dt)

    # 移动到默认位置
    def move_to_default_pos(self):
        print('Moving to default pos.')
        # Safety: ensure spool speed motor (id19) is stopped while repositioning joints.
        create_zero_velocity_cmd(self.robot)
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

            # Keep stopping spool continuously (avoid stale speed cmd).
            create_zero_velocity_cmd(self.robot)

            time.sleep(self.config.control_dt)

        return True

    # 在默认位置等待，直到按下按钮A，或按下LB进入阻尼
    def default_pos_state(self):
        print("Enter default pos state.")
        print("Waiting for Button A to start policy, or LB for damping...")

        if self.gamepad is None:
            raise RuntimeError("Gamepad is not available; cannot enter default_pos_state")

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

            # Safety: keep spool speed at 0 while holding default pose.
            create_zero_velocity_cmd(self.robot)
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

    def print_pitch_angle(self):
        pitch_value = self.pitch_sensor.get_angle()
        if pitch_value is not None:
            print(f"Pitch Angle: {pitch_value:.3f} degrees")
        else:
            print("No pitch angle data available.")

    def print_yaw_angle(self):
        yaw_value = self.yaw_sensor.get_angle()
        tether_yaw = self.yaw_sensor.get_body_fixed_yaw(
            yaw_value=yaw_value,
            offset_rad=self.config.offset_deg,
        )
        if yaw_value is not None and tether_yaw is not None:
            print(f"Yaw Sensor: {float(yaw_value):.3f} deg")
            print(f"Policy Tether Yaw: {tether_yaw:.3f} rad")
        else:
            print("No yaw angle data available.")

    def run(self):
        if self.gamepad is None:
            raise RuntimeError("Gamepad is not available; cannot run control loop")

        self.counter += 1
        # Monotonic host time is used for interval/order validation. Unlike
        # wall-clock time it cannot jump backwards after NTP/manual correction.
        observation_timestamp_ns = self._wait_for_control_tick()
        for i in range(18):
            self.qj[i] = self.robot.motor_state_buffer.position[i]
            self.dqj[i] = self.robot.motor_state_buffer.velocity[i]

        self.spool_q[0] = self.robot.spool_state_buffer.position[0]
        # Snapshot tau_actual_k before computing/writing the new command u_k.
        # Do not read this shared driver buffer again for the same CSV row.
        spool_torque_actual_pre_action = float(2.1 * self.robot.spool_state_buffer.torque[0])
        spool_speed_actual_rpm = float(self.robot.spool_state_buffer.velocity[0]) * 60.0 / (2.0 * np.pi)
        vel = self.imu.get_linear_velocity()
        imu_data = self.imu.get_imu_data()
        grav = self.imu.get_gravity_acceleration()

        # tension_value = self.tension_sensor.get_cable_tension()
        tension_value = self.tension_sensor.get_calibrated_tension()
        tension_sensor_valid = tension_value is not None and np.isfinite(tension_value)
        if not tension_sensor_valid:
            tension_value = 0.0
            
        pitch_value = self.pitch_sensor.get_angle()
        if pitch_value is None or not np.isfinite(pitch_value):
            pitch_value = 0.0
            
        # The yaw encoder is fixed to the trunk, so its degree reading directly
        # measures tether yaw relative to the body.  Do not combine it with the
        # spool motor position as the old differential mechanism did.
        yaw_value = self.yaw_sensor.get_angle()
        tether_yaw = self.yaw_sensor.get_body_fixed_yaw(
            yaw_value=yaw_value,
            offset_rad=self.config.offset_deg,
        )
        if tether_yaw is None or not np.isfinite(tether_yaw):
            tether_yaw = 0.0

        tether_yaw = 0 
        tether_direction_body = tether_direction_from_yaw_pitch(
            float(tether_yaw), float(pitch_value)
        )

        # tether_direction_body = tether_direction_from_yaw_pitch(
        #     float(0.0), float(0.0)
        # )
        # Integrated linear velocity is retained only for CSV logging. A
        # missing/invalid estimate must not suppress the GRU's gyro or gravity
        # inputs, because replacing that velocity is the estimator's purpose.
        linvel = np.zeros(3, dtype=np.float32)
        velocity_valid = False
        if vel is not None:
            measured_linvel = np.asarray(vel, dtype=np.float32)
            if measured_linvel.shape == (3,) and np.all(np.isfinite(measured_linvel)):
                linvel = measured_linvel
                velocity_valid = True

        if imu_data is None or grav is None:
            # 如果没有 IMU 数据，使用全 0
            ang_vel = np.zeros(3, dtype=np.float32)
            gravity_orientation = np.array([0.0, 0.0, -1.0], dtype=np.float32)  # 假设重力向下
            body_linear_acceleration = np.zeros(3, dtype=np.float32)
            imu_signal_valid = False
        else:
            ang_vel = np.asarray(
                [imu_data['gyro_x'], imu_data['gyro_y'], imu_data['gyro_z']], dtype=np.float32
            )
            gravity_orientation = np.asarray(grav, dtype=np.float32)
            body_linear_acceleration = np.asarray(
                [imu_data['acc_x'], imu_data['acc_y'], imu_data['acc_z']], dtype=np.float32
            )
            imu_signal_valid = bool(
                np.all(np.isfinite(ang_vel))
                and np.all(np.isfinite(gravity_orientation))
                and np.all(np.isfinite(body_linear_acceleration))
            )

            # Match sim2sim convention: gravity is a unit vector in body frame.
            g_norm = float(np.linalg.norm(gravity_orientation))
            if g_norm > 1e-6:
                gravity_orientation = gravity_orientation / g_norm

        imu_valid = bool(imu_signal_valid and velocity_valid)


        cmd = self.gamepad.get_command()
        
        self.cmd[0] = np.float32(cmd[0])
        self.cmd[1] = np.float32(cmd[1])
        self.cmd[2] = np.float32(cmd[2])

        qj_obs = self.qj.copy()
        qj_obs = qj_obs - self.config.default_angles
        dqj_obs = self.dqj.copy()
        dqj_obs = dqj_obs 

        # tension_value = float(0.0)

        # Exact 68-D training order. Body linear velocity is estimated by the
        # GRU and therefore remains available only to logging below.
        self.obs[:] = build_observation(
            ang_vel * self.ang_vel_scale,
            gravity_orientation,
            qj_obs * self.dof_pos_scale,
            dqj_obs * self.dof_vel_scale,
            self.action,
            self.cmd * self.config.command_scale,
            max(float(tension_value), 0.0),
            #self.target_tension, # 不对0.0
            tether_direction_body,
        )
        self.action = self.policy.predict(self.obs)
        estimated_state = self.policy.last_estimate
        if estimated_state is None or not np.all(np.isfinite(estimated_state[:3])):
            raise RuntimeError("Policy did not provide a finite velocity estimate")
        self.estimated_lin_vel_body[:] = estimated_state[:3]

        # The loader applies the policy-wide +/-10 safety clip. Keep the raw
        # cable action in last_action; clip only the command sent to hardware.
        self.action[0:18] = np.clip(self.action[0:18], -10.0, 10.0)
        cable_action = np.clip(
            self.action[18],
            self.config.cable_action_range[0],
            self.config.cable_action_range[1],
        )

        target_dof_pos = self.config.default_angles + self.action[0:18] * self.config.action_scale
        # target_dof_pos = self.config.default_angles
        
        target_tension = cable_action * self.config.tension_action_scale
        if self.estimated_lin_vel_body[0] < -0.1:
            target_tension = max(0.0, float(target_tension) - 60.0)
        self.target_tension = np.float32(target_tension)

        for i in range(18):
            q = target_dof_pos[i]
            #motor_id = int(self.config.joint2motor_idx[i])
            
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

            self.robot.motor_command_buffer.kp[i] = float(self._kp_policy[i])
            self.robot.motor_command_buffer.kd[i] = float(self._kd_policy[i])
            self.robot.motor_command_buffer.target_position[i] = q
            self.robot.motor_command_buffer.target_velocity[i] = 0.0
            self.robot.motor_command_buffer.feedforward_torque[i] = 0.0


            # motor_id 仅用于对照打印
            # motor_id = self.config.joint2motor_idx[i]
            # print(f"policy_idx: [{i}] | motor_id: [{motor_id}] | q: [{q}]")
            #print(f"Vel: [{vel[0]:6.3f}, {vel[1]:6.3f}, {vel[2]:6.3f}] | Grav: [{grav[0]:6.3f}, {grav[1]:6.3f}, {grav[2]:6.3f}]")
            

        # Spool speed command from reference/actual tension alignment.
        # Use the estimator's body-frame forward velocity in m/s.
        spool_speed_rpm,feedback_rpm, rff_rpm = self.tension_speed_controller.step(
            speed_input=float(self.estimated_lin_vel_body[0]),
            #speed_input=float(cmd[0]),
            #speed_input=float(linvel[0]),
            yaw=float(tether_yaw),
            tension_ref=float(target_tension),
            tension_meas=float(tension_value),
        )

        self.robot.spool_command_buffer.target_speed_rpm[0] = float(spool_speed_rpm)

        # Write after u_k has been computed, while retaining the pre-action
        # observation and the distinct u_{k-1}.
        speed_limit_rpm = float(self.config.tsc_speed_limit_rpm)
        saturation_flag = abs(float(spool_speed_rpm)) >= max(speed_limit_rpm - 1e-6, 0.0)
        self.pre_tension_logger.write(
            timestamp_ns=observation_timestamp_ns,
            force_raw_n=float(tension_value),
            # 实际力矩
            torque_actual_nm=spool_torque_actual_pre_action,
            # 速度模式不直接发送力矩命令
            torque_command_prev_nm=0.0,
            torque_command_issued_nm=0.0,
            # 上一帧和当前帧的期望转速，以及实际转速
            motor_speed_command_prev_rpm=float(self._previous_spool_speed_command_rpm),
            motor_speed_command_rpm=float(spool_speed_rpm),
            motor_speed_actual_rpm=float(spool_speed_actual_rpm),
            motor_position_rad=float(self.spool_q[0]),
            force_reference_n=float(target_tension),        
            velocity_command=self.cmd * self.config.command_scale,
            # Store the physical joint-position increment seen by the actuator,
            # not the raw dimensionless policy output.
            policy_action=self.action[:18] * float(self.config.action_scale),
            joint_position=self.qj,
            joint_velocity=self.dqj,
            body_gravity_vector=gravity_orientation,
            body_angular_velocity=ang_vel,
            body_linear_velocity=linvel,
            body_linear_acceleration=body_linear_acceleration,
            imu_valid=imu_valid,
            tension_sensor_valid=tension_sensor_valid,
            saturation_flag=saturation_flag,
            emergency_flag=False,
        )
        self._previous_spool_speed_command_rpm = float(spool_speed_rpm)
        compute_time_ns = time.monotonic_ns() - observation_timestamp_ns
        self._max_compute_time_ns = max(self._max_compute_time_ns, compute_time_ns)
        if compute_time_ns > self._control_period_ns:
            self._compute_overrun_count += 1


if __name__ == "__main__":

    config_path = (
        f"{config_hexapod_tethered_estimate.ROOT_DIR}/deploy/deploy_real/"
        "configs/hexapod_tethered_estimate.yaml"
    )
    config = Config(config_path)

    # ChannelFactoryInitialize(0, args.net)

    controller = Controller(config)

    time.sleep(1) # 等待系统稳定
    controller.print_initial_joint_positions()
    controller.print_imu_data()
    controller.print_pitch_angle()

    controller.print_yaw_angle()

    controller.zero_torque_state()
    enter_policy = controller.move_to_default_pos()
    if enter_policy:
        enter_policy = controller.default_pos_state()

    if enter_policy:
        print("Start main control loop. Press LB to exit.")

    while enter_policy:
        try:
            # 先处理安全按键，避免按下 LB/Y 后再多执行一次策略。
            if controller.gamepad.get_button_lb() == 1:
                break

            if controller.gamepad.get_button_y() == 1:
                # Safety: stop spool speed motor immediately on Y.
                create_zero_velocity_cmd(controller.robot)
                # Do not put the blocking default-position pause and the
                # resumed policy loop in the same training trajectory.
                if not controller.move_to_default_pos():
                    break
                # 进入默认位置保持状态，A 恢复策略，LB 进入阻尼。
                if not controller.default_pos_state():
                    break
                create_zero_velocity_cmd(controller.robot)
                controller.start_new_training_trajectory()
                continue

            controller.run()
            if (
                controller.timing_warning_message is not None
                and controller._timing_warning_sequence
                != controller._timing_warning_reported_sequence
            ):
                print(f"[Timing] warning: {controller.timing_warning_message}")
                controller._timing_warning_reported_sequence = (
                    controller._timing_warning_sequence
                )
            
        except KeyboardInterrupt:
            break


    if getattr(controller, "gamepad", None) is not None:
        try:
            controller.gamepad.stop()
        except Exception:
            pass

    controller.print_timing_summary()

    # The learning trajectory ends with the policy loop; close it before the
    # potentially long damping phase so the CSV header and final buffered rows
    # are guaranteed to be on disk.
    if getattr(controller, "pre_tension_logger", None) is not None:
        controller.pre_tension_logger.close()

    print("Entering damping mode to lower the robot safely. Press Ctrl+C to exit completely.")
    # Keep sending damping command continuously to keep the robot in damping mode
    try:
        while True:
            create_damping_cmd(controller.robot)
            create_zero_velocity_cmd(controller.robot)
            time.sleep(config.control_dt)
    except KeyboardInterrupt:
        pass
        
    print('Exit')
