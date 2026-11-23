import csv
import math
import os
import time
from datetime import datetime

import config_hexapod_tethered_prediction
import numpy as np
import torch

from common.command_helper_hexapod import (
    create_damping_cmd,
    create_zero_cmd,
    create_zero_velocity_cmd,
)
from config_hexapod_tethered_prediction import (
    ACTION_DIM,
    FRAME_DIM,
    LEG_ACTION_DIM,
    OBSERVATION_DIM,
    TERM_WIDTHS,
    Config,
)
from hexapod_tethered_estimate_utils import tether_direction_from_yaw_pitch
from hexapod_tethered_utils.cable_arm_yaw_sensor import CableArmYawSensor
from hexapod_tethered_utils.cable_end_pitch_sensor import CableEndPitchSensor
from hexapod_tethered_utils.cable_tension_sensor import CableTensionSensor
from hexapod_tethered_utils.joystick_reader import Gamepad
from imu_sdk_deta40.imu_sdk import IMUSDK
from motor_igh_sdk.deploy_real_el4090_pysoem_spool_speed import (
    RL_Real_PySOEM_WithSpoolSpeed,
)


class PredictionCsvLogger:
    def __init__(
        self,
        directory: str,
        trajectory_id: str,
        control_dt: float,
        flush_every_n: int = 50,
    ) -> None:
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
                print(f"[PredictionCSV][WARN] cannot restore ownership: {exc}")
        self._fieldnames = self._make_fieldnames()
        self._writer = csv.DictWriter(self._file, fieldnames=self._fieldnames)
        self._writer.writeheader()
        print(f"[PredictionCSV] logging enabled: {self.path}")

    @staticmethod
    def _names(prefix: str, size: int):
        return [f"{prefix}_{i}" for i in range(size)]

    @classmethod
    def _make_fieldnames(cls):
        scalar = [
            "timestamp_ns",
            "trajectory_id",
            "sample_index",
            "control_dt_s",
            "force_raw_n",
            "torque_actual_nm",
            "motor_speed_command_prev_rpm",
            "motor_speed_command_rpm",
            "motor_speed_actual_rpm",
            "policy_line_speed_target_mps",
            "line_speed_command_mps",
            "line_speed_actual_mps",
            "winch_natural_length_m",
            "imu_valid",
            "tension_sensor_valid",
            "winch_encoder_valid",
            "saturation_flag",
            "emergency_flag",
            "data_valid_flag",
        ]
        vectors = []
        for name, size in (
            ("velocity_command", 3),
            ("policy_action", ACTION_DIM),
            ("executed_action", ACTION_DIM),
            ("joint_position", 18),
            ("joint_velocity", 18),
            ("body_gravity_vector", 3),
            ("body_angular_velocity", 3),
            ("body_linear_velocity", 3),
            ("body_linear_acceleration", 3),
            ("tether_direction_body", 3),
            ("estimated_foot_contact", 6),
            ("gait", 2),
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

    def write(
        self,
        *,
        timestamp_ns: int,
        force_raw_n: float,
        torque_actual_nm: float,
        motor_speed_command_prev_rpm: float,
        motor_speed_command_rpm: float,
        motor_speed_actual_rpm: float,
        policy_line_speed_target_mps: float,
        line_speed_command_mps: float,
        line_speed_actual_mps: float,
        winch_natural_length_m: float,
        velocity_command,
        policy_action,
        executed_action,
        joint_position,
        joint_velocity,
        body_gravity_vector,
        body_angular_velocity,
        body_linear_velocity,
        body_linear_acceleration,
        tether_direction_body,
        estimated_foot_contact,
        gait,
        imu_valid: bool,
        tension_sensor_valid: bool,
        winch_encoder_valid: bool,
        saturation_flag: bool,
        emergency_flag: bool = False,
    ) -> None:
        row = {
            "timestamp_ns": int(timestamp_ns),
            "trajectory_id": self.trajectory_id,
            "sample_index": self._rows,
            "control_dt_s": self.control_dt,
            "force_raw_n": float(force_raw_n),
            "torque_actual_nm": float(torque_actual_nm),
            "motor_speed_command_prev_rpm": float(
                motor_speed_command_prev_rpm
            ),
            "motor_speed_command_rpm": float(motor_speed_command_rpm),
            "motor_speed_actual_rpm": float(motor_speed_actual_rpm),
            "policy_line_speed_target_mps": float(policy_line_speed_target_mps),
            "line_speed_command_mps": float(line_speed_command_mps),
            "line_speed_actual_mps": float(line_speed_actual_mps),
            "winch_natural_length_m": float(winch_natural_length_m),
            "imu_valid": int(imu_valid),
            "tension_sensor_valid": int(tension_sensor_valid),
            "winch_encoder_valid": int(winch_encoder_valid),
            "saturation_flag": int(saturation_flag),
            "emergency_flag": int(emergency_flag),
            "data_valid_flag": int(
                imu_valid and tension_sensor_valid and winch_encoder_valid
            ),
        }
        self._put_vector(row, "velocity_command", velocity_command, 3)
        self._put_vector(row, "policy_action", policy_action, ACTION_DIM)
        self._put_vector(row, "executed_action", executed_action, ACTION_DIM)
        self._put_vector(row, "joint_position", joint_position, 18)
        self._put_vector(row, "joint_velocity", joint_velocity, 18)
        self._put_vector(row, "body_gravity_vector", body_gravity_vector, 3)
        self._put_vector(row, "body_angular_velocity", body_angular_velocity, 3)
        self._put_vector(row, "body_linear_velocity", body_linear_velocity, 3)
        self._put_vector(
            row, "body_linear_acceleration", body_linear_acceleration, 3
        )
        self._put_vector(row, "tether_direction_body", tether_direction_body, 3)
        self._put_vector(row, "estimated_foot_contact", estimated_foot_contact, 6)
        self._put_vector(row, "gait", gait, 2)
        self._writer.writerow(row)
        self._rows += 1
        if self._rows % self.flush_every_n == 0:
            self._file.flush()

    def start_new_trajectory(self, trajectory_id: str) -> None:
        self._file.flush()
        self.trajectory_id = trajectory_id
        self._rows = 0

    def close(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None


class Controller:
    def __init__(self, config: Config) -> None:
        self.config = config

        self.gamepad = None
        if Gamepad is not None:
            try:
                self.gamepad = Gamepad()
            except Exception as exc:
                print(f"[gamepad] disabled due to error: {exc}")

        self.ang_vel_scale = config.ang_vel
        self.dof_pos_scale = config.dof_pos
        self.dof_vel_scale = config.dof_vel
        self.lin_vel_scale = config.lin_vel
        self._kp_policy, self._kd_policy = self._build_policy_joint_gains()

        self.policy = torch.jit.load(
            config.policy_path, map_location=config.policy_device
        ).eval()
        self._warm_up()

        self.qj = np.zeros(config.num_leggeds_actions, dtype=np.float32)
        self.dqj = np.zeros(config.num_leggeds_actions, dtype=np.float32)
        self.action = np.zeros(config.num_actions, dtype=np.float32)
        self.executed_action = np.zeros(config.num_actions, dtype=np.float32)
        self.executed_action[:LEG_ACTION_DIM] = config.default_angles
        self.target_dof_pos = config.default_angles.copy()
        self.cmd = np.zeros(3, dtype=np.float32)
        self.obs = np.zeros(config.num_obs, dtype=np.float32)
        self.history = np.zeros(
            (config.history_length, config.frame_dim), dtype=np.float32
        )
        self.history_initialized = False
        self.policy_step = 0

        self._winch_encoder_origin_rad = None
        self._winch_natural_length_m = float(config.winch_initial_length_m)
        self._winch_actual_line_speed_mps = 0.0
        self._winch_filtered_line_speed_mps = 0.0
        self._previous_spool_speed_command_rpm = 0.0

        self._control_period_ns = int(round(config.control_dt * 1e9))
        self._next_cycle_start_ns = None

        self.script_name = os.path.splitext(os.path.basename(__file__))[0]
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        script_dir = os.path.dirname(os.path.abspath(__file__))
        self.log_dir = os.path.join(
            script_dir,
            "data_logs",
            self.script_name,
            f"{self.script_name}_{timestamp}",
        )
        self.trajectory_id = f"{self.script_name}_trajectory_{timestamp}"
        self.logger = PredictionCsvLogger(
            self.log_dir,
            self.trajectory_id,
            config.control_dt,
        )

        self.robot = RL_Real_PySOEM_WithSpoolSpeed("enp109s0")
        self.robot_start = self.robot.start()
        if not self.robot_start:
            print("[WARNING] Robot start failed. Will use zero data.")

        self.imu = IMUSDK(port="/dev/ttyUSB_imu", baudrate=921600)
        self.imu_started = self.imu.start()
        if not self.imu_started:
            print("[WARNING] IMU start failed. Will use zero data.")

        self.tension_sensor = CableTensionSensor(
            port="/dev/ttyUSB_cable_tension", baudrate=115200
        )
        self.tension_started = self.tension_sensor.start()
        if not self.tension_started:
            print("[WARNING] Tension sensor start failed. Will use zero data.")

        self.pitch_sensor = CableEndPitchSensor(
            port="/dev/ttyUSB_pitch", baudrate=115200
        )
        self.pitch_started = self.pitch_sensor.start()
        if not self.pitch_started:
            print("[WARNING] Pitch sensor start failed. Will use zero data.")

        self.yaw_sensor = CableArmYawSensor(
            port="/dev/ttyUSB_yaw", baudrate=115200
        )
        self.yaw_started = self.yaw_sensor.start()
        if not self.yaw_started:
            print("[WARNING] Yaw sensor start failed. Will use zero data.")

        print(
            "[Prediction][WARN] The real robot has no foot contact sensors; "
            "the six contact inputs use the training tripod clock."
        )

    def __del__(self):
        logger = getattr(self, "logger", None)
        if logger is not None:
            try:
                logger.close()
            except Exception:
                pass
        log_dir = getattr(self, "log_dir", None)
        if log_dir is not None:
            print(f"[Logging] CSV file saved to {log_dir}")

    def _build_policy_joint_gains(self):
        group1 = {13, 7, 1, 16, 10, 4}
        group2 = {18, 9, 3, 15, 11, 6}
        group3 = {17, 8, 2, 14, 12, 5}
        kp = np.zeros(18, dtype=np.float32)
        kd = np.zeros(18, dtype=np.float32)
        for policy_idx in range(18):
            motor_id = int(self.config.joint2motor_idx[policy_idx])
            if motor_id in group1 or motor_id in group2 or motor_id in group3:
                kp[policy_idx] = 100.0
                kd[policy_idx] = 3.0
            else:
                print(f"[WARNING] motor_id {motor_id} is not in a gain group")
        return kp, kd

    def _warm_up(self):
        observation = torch.zeros(
            (1, OBSERVATION_DIM),
            dtype=torch.float32,
            device=self.config.policy_device,
        )
        with torch.inference_mode():
            for _ in range(10):
                output = self.policy(observation)
        if tuple(output.shape) != (1, ACTION_DIM):
            raise RuntimeError(
                f"policy output must be (1, {ACTION_DIM}), got {tuple(output.shape)}"
            )
        print("Prediction network has been warmed up.")

    def _wait_for_control_tick(self) -> int:
        if self._next_cycle_start_ns is not None:
            remaining_ns = self._next_cycle_start_ns - time.monotonic_ns()
            if remaining_ns > 0:
                time.sleep(remaining_ns * 1e-9)
        timestamp_ns = time.monotonic_ns()
        self._next_cycle_start_ns = timestamp_ns + self._control_period_ns
        return timestamp_ns

    def reset_policy_state(self):
        self.action.fill(0.0)
        self.executed_action.fill(0.0)
        self.executed_action[:LEG_ACTION_DIM] = self.config.default_angles
        self.history.fill(0.0)
        self.history_initialized = False
        self.policy_step = 0
        self._winch_filtered_line_speed_mps = 0.0
        self._previous_spool_speed_command_rpm = 0.0
        self._next_cycle_start_ns = None

    def start_new_training_trajectory(self) -> None:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.trajectory_id = f"{self.script_name}_trajectory_{timestamp}"
        self.logger.start_new_trajectory(self.trajectory_id)
        self.reset_policy_state()

    def _update_winch_state(self) -> bool:
        motor_position = float(self.robot.spool_state_buffer.position[0])
        motor_velocity = float(self.robot.spool_state_buffer.velocity[0])
        if not np.isfinite(motor_position) or not np.isfinite(motor_velocity):
            self._winch_actual_line_speed_mps = 0.0
            return False
        if self._winch_encoder_origin_rad is None:
            self._winch_encoder_origin_rad = motor_position
            self._winch_natural_length_m = float(
                self.config.winch_initial_length_m
            )
        drum_delta = (
            motor_position - float(self._winch_encoder_origin_rad)
        ) / self.config.winch_gear_ratio
        length = (
            self.config.winch_initial_length_m
            + self.config.winch_payout_sign_from_motor
            * self.config.winch_radius_m
            * drum_delta
        )
        self._winch_natural_length_m = float(
            np.clip(
                length,
                self.config.winch_min_length_m,
                self.config.winch_max_length_m,
            )
        )
        self._winch_actual_line_speed_mps = float(
            self.config.winch_payout_sign_from_motor
            * self.config.winch_radius_m
            * motor_velocity
            / self.config.winch_gear_ratio
        )
        return True

    def _line_speed_to_motor_rpm(self, line_speed_mps: float) -> float:
        return float(
            self.config.winch_payout_sign_from_motor
            * line_speed_mps
            * self.config.winch_gear_ratio
            / self.config.winch_radius_m
            * 60.0
            / (2.0 * math.pi)
        )

    def _motor_rpm_to_line_speed(self, motor_rpm: float) -> float:
        return float(
            self.config.winch_payout_sign_from_motor
            * motor_rpm
            * (2.0 * math.pi / 60.0)
            * self.config.winch_radius_m
            / self.config.winch_gear_ratio
        )

    def _filter_line_speed(self, target_speed: float) -> float:
        substeps = round(self.config.control_dt / self.config.physics_dt)
        for _ in range(substeps):
            delta = (target_speed - self._winch_filtered_line_speed_mps) * (
                1.0
                - math.exp(
                    -self.config.physics_dt / self.config.winch_response_time_s
                )
            )
            max_delta = (
                self.config.winch_acceleration_limit_mps2
                * self.config.physics_dt
            )
            self._winch_filtered_line_speed_mps += float(
                np.clip(delta, -max_delta, max_delta)
            )
        return self._winch_filtered_line_speed_mps

    def _gait_inputs(self, command: np.ndarray):
        elapsed = self.policy_step * self.config.control_dt
        phase = (elapsed % self.config.gait_cycle_time) / self.config.gait_cycle_time
        angle = 2.0 * math.pi * phase
        gait = np.asarray((math.sin(angle), math.cos(angle)), dtype=np.float32)
        moving = (
            float(np.linalg.norm(command[:2])) + abs(float(command[2]))
            > self.config.command_threshold
        )
        if not moving:
            contact = np.ones(6, dtype=np.float32)
        elif phase < 0.5:
            contact = np.asarray((1, 0, 1, 0, 1, 0), dtype=np.float32)
        else:
            contact = np.asarray((0, 1, 0, 1, 0, 1), dtype=np.float32)
        return contact, gait

    def _build_observation(self, frame: np.ndarray) -> np.ndarray:
        if frame.shape != (FRAME_DIM,):
            raise ValueError(f"frame must have shape ({FRAME_DIM},), got {frame.shape}")
        if not self.history_initialized:
            self.history[:] = frame
            self.history_initialized = True
        else:
            self.history[:-1] = self.history[1:]
            self.history[-1] = frame

        # MJLab concatenates each term's complete history before the next term.
        fields = []
        start = 0
        for width in TERM_WIDTHS:
            fields.append(self.history[:, start : start + width].reshape(-1))
            start += width
        observation = np.concatenate(fields).astype(np.float32, copy=False)
        if observation.shape != (OBSERVATION_DIM,):
            raise RuntimeError(f"invalid history observation: {observation.shape}")
        return observation

    def zero_torque_state(self):
        print("Enter zero torque state.")
        print("Waiting for the Y signal to default pos...")
        if self.gamepad is None:
            raise RuntimeError("Gamepad is not available")
        while self.gamepad.get_button_y() != 1:
            create_zero_cmd(self.robot)
            create_zero_velocity_cmd(self.robot)
            time.sleep(self.config.control_dt)

    def move_to_default_pos(self):
        print("Moving to default pos.")
        create_zero_velocity_cmd(self.robot)
        num_step = int(2.0 / self.config.control_dt)
        init_dof_pos = np.zeros(18, dtype=np.float32)
        for i in range(18):
            init_dof_pos[i] = self.robot.motor_state_buffer.position[i]
        for i in range(num_step):
            if self.gamepad.get_button_lb() == 1:
                return False
            alpha = i / num_step
            for j in range(18):
                q = (
                    init_dof_pos[j] * (1.0 - alpha)
                    + self.config.default_angles[j] * alpha
                )
                self.robot.motor_command_buffer.kp[j] = 150.0
                self.robot.motor_command_buffer.kd[j] = 11.0
                self.robot.motor_command_buffer.target_position[j] = q
                self.robot.motor_command_buffer.target_velocity[j] = 0.0
                self.robot.motor_command_buffer.feedforward_torque[j] = 0.0
            create_zero_velocity_cmd(self.robot)
            time.sleep(self.config.control_dt)
        return True

    def default_pos_state(self):
        print("Enter default pos state.")
        print("Waiting for Button A to start policy, or LB for damping...")
        while True:
            if self.gamepad.get_button_lb() == 1:
                return False
            if self.gamepad.get_button_a() == 1:
                self.reset_policy_state()
                return True
            for i in range(18):
                self.robot.motor_command_buffer.kp[i] = 150.0
                self.robot.motor_command_buffer.kd[i] = 11.0
                self.robot.motor_command_buffer.target_position[i] = (
                    self.config.default_angles[i]
                )
                self.robot.motor_command_buffer.target_velocity[i] = 0.0
                self.robot.motor_command_buffer.feedforward_torque[i] = 0.0
            create_zero_velocity_cmd(self.robot)
            time.sleep(self.config.control_dt)

    def print_initial_joint_positions(self):
        print("Initial joint positions:")
        for i in range(18):
            motor_id = self.config.joint2motor_idx[i]
            pos = self.robot.motor_state_buffer.position[i]
            print(
                f"policy_idx {i:02d} (motor_id {motor_id:02d}), "
                f"Position: {pos:.3f}"
            )

    def print_imu_data(self):
        for _ in range(10):
            vel = self.imu.get_linear_velocity()
            grav = self.imu.get_gravity_acceleration()
            if vel is not None and grav is not None:
                print(
                    f"Vel: [{vel[0]:+7.3f}, {vel[1]:+7.3f}, {vel[2]:+7.3f}] | "
                    f"Grav: [{grav[0]:+7.3f}, {grav[1]:+7.3f}, {grav[2]:+7.3f}]"
                )
            time.sleep(0.1)

    def run(self):
        if self.gamepad is None:
            raise RuntimeError("Gamepad is not available")

        timestamp_ns = self._wait_for_control_tick()
        for i in range(18):
            self.qj[i] = self.robot.motor_state_buffer.position[i]
            self.dqj[i] = self.robot.motor_state_buffer.velocity[i]

        spool_torque = float(2.1 * self.robot.spool_state_buffer.torque[0])
        spool_velocity = float(self.robot.spool_state_buffer.velocity[0])
        winch_encoder_valid = self._update_winch_state()
        if not winch_encoder_valid:
            create_zero_velocity_cmd(self.robot)
            raise RuntimeError("winch encoder data is invalid")
        spool_speed_actual_rpm = spool_velocity * 60.0 / (2.0 * math.pi)

        vel = self.imu.get_linear_velocity()
        imu_data = self.imu.get_imu_data()
        grav = self.imu.get_gravity_acceleration()
        tension_value = self.tension_sensor.get_calibrated_tension()
        tension_sensor_valid = bool(
            tension_value is not None and np.isfinite(tension_value)
        )
        if not tension_sensor_valid:
            tension_value = 0.0

        pitch_value = self.pitch_sensor.get_angle()
        if pitch_value is None or not np.isfinite(pitch_value):
            pitch_value = 0.0
        yaw_value = self.yaw_sensor.get_angle()
        tether_yaw = self.yaw_sensor.get_body_fixed_yaw(
            yaw_value=yaw_value,
            offset_rad=self.config.offset_deg,
        )
        if tether_yaw is None or not np.isfinite(tether_yaw):
            tether_yaw = 0.0
        tether_direction_body = tether_direction_from_yaw_pitch(
            float(tether_yaw), float(pitch_value)
        )

        linvel = np.zeros(3, dtype=np.float32)
        velocity_valid = False
        if vel is not None:
            measured_linvel = np.asarray(vel, dtype=np.float32)
            if measured_linvel.shape == (3,) and np.all(np.isfinite(measured_linvel)):
                linvel = measured_linvel
                velocity_valid = True

        if imu_data is None or grav is None:
            ang_vel = np.zeros(3, dtype=np.float32)
            gravity_orientation = np.asarray((0.0, 0.0, -1.0), dtype=np.float32)
            body_linear_acceleration = np.zeros(3, dtype=np.float32)
            imu_signal_valid = False
        else:
            ang_vel = np.asarray(
                (imu_data["gyro_x"], imu_data["gyro_y"], imu_data["gyro_z"]),
                dtype=np.float32,
            )
            gravity_orientation = np.asarray(grav, dtype=np.float32)
            body_linear_acceleration = np.asarray(
                (imu_data["acc_x"], imu_data["acc_y"], imu_data["acc_z"]),
                dtype=np.float32,
            )
            imu_signal_valid = bool(
                np.all(np.isfinite(ang_vel))
                and np.all(np.isfinite(gravity_orientation))
                and np.all(np.isfinite(body_linear_acceleration))
            )
            gravity_norm = float(np.linalg.norm(gravity_orientation))
            if gravity_norm > 1.0e-6:
                gravity_orientation /= gravity_norm
            else:
                gravity_orientation[:] = (0.0, 0.0, -1.0)
                imu_signal_valid = False
        imu_valid = bool(imu_signal_valid and velocity_valid)

        command = self.gamepad.get_command()
        self.cmd[:] = np.clip(command, -1.0, 1.0)
        physical_command = self.cmd * self.config.command_scale
        foot_contact, gait = self._gait_inputs(physical_command)

        frame = np.concatenate(
            (
                ang_vel * self.ang_vel_scale,
                gravity_orientation,
                (self.qj - self.config.default_angles) * self.dof_pos_scale,
                self.dqj * self.dof_vel_scale,
                self.executed_action,
                physical_command,
                np.asarray((max(float(tension_value), 0.0),), dtype=np.float32),
                tether_direction_body,
                np.asarray((self._winch_actual_line_speed_mps,), dtype=np.float32),
                np.asarray((self._winch_natural_length_m,), dtype=np.float32),
                foot_contact,
                gait,
                np.asarray((float(self.policy_step > 0),), dtype=np.float32),
            )
        ).astype(np.float32, copy=False)
        self.obs[:] = self._build_observation(frame)

        observation = torch.from_numpy(self.obs).unsqueeze(0).to(
            self.config.policy_device
        )
        with torch.inference_mode():
            action_tensor = self.policy(observation)
        if tuple(action_tensor.shape) != (1, ACTION_DIM):
            raise RuntimeError(f"invalid policy output shape: {action_tensor.shape}")
        self.action[:] = action_tensor[0].detach().cpu().numpy()
        if not np.all(np.isfinite(self.action)):
            create_zero_velocity_cmd(self.robot)
            raise RuntimeError("policy produced NaN or infinity")

        joint_action = np.clip(
            self.action[:LEG_ACTION_DIM],
            -self.config.joint_action_clip,
            self.config.joint_action_clip,
        )
        self.target_dof_pos[:] = (
            self.config.default_angles + joint_action * self.config.action_scale
        )
        for i in range(18):
            self.robot.motor_command_buffer.kp[i] = float(self._kp_policy[i])
            self.robot.motor_command_buffer.kd[i] = float(self._kd_policy[i])
            self.robot.motor_command_buffer.target_position[i] = float(
                self.target_dof_pos[i]
            )
            self.robot.motor_command_buffer.target_velocity[i] = 0.0
            self.robot.motor_command_buffer.feedforward_torque[i] = 0.0

        policy_line_speed = float(
            np.clip(
                self.action[LEG_ACTION_DIM],
                self.config.cable_action_range[0],
                self.config.cable_action_range[1],
            )
        )
        at_min = self._winch_natural_length_m <= self.config.winch_min_length_m + 1e-6
        at_max = self._winch_natural_length_m >= self.config.winch_max_length_m - 1e-6
        target_line_speed = policy_line_speed
        if (at_min and target_line_speed < 0.0) or (
            at_max and target_line_speed > 0.0
        ):
            target_line_speed = 0.0
        filtered_line_speed = self._filter_line_speed(target_line_speed)
        if (at_min and filtered_line_speed < 0.0) or (
            at_max and filtered_line_speed > 0.0
        ):
            filtered_line_speed = 0.0
            self._winch_filtered_line_speed_mps = 0.0

        rpm_unclipped = self._line_speed_to_motor_rpm(filtered_line_speed)
        spool_speed_rpm = float(
            np.clip(
                rpm_unclipped,
                -self.config.winch_max_motor_rpm,
                self.config.winch_max_motor_rpm,
            )
        )
        issued_line_speed = self._motor_rpm_to_line_speed(spool_speed_rpm)
        self._winch_filtered_line_speed_mps = issued_line_speed
        self.robot.spool_command_buffer.target_speed_rpm[0] = spool_speed_rpm

        self.executed_action[:LEG_ACTION_DIM] = self.target_dof_pos
        self.executed_action[LEG_ACTION_DIM] = policy_line_speed
        saturation_flag = bool(
            abs(float(self.action[LEG_ACTION_DIM]))
            > self.config.winch_max_line_speed_mps + 1e-6
            or abs(rpm_unclipped) > self.config.winch_max_motor_rpm + 1e-6
            or target_line_speed != policy_line_speed
        )
        self.logger.write(
            timestamp_ns=timestamp_ns,
            force_raw_n=float(tension_value),
            torque_actual_nm=spool_torque,
            motor_speed_command_prev_rpm=self._previous_spool_speed_command_rpm,
            motor_speed_command_rpm=spool_speed_rpm,
            motor_speed_actual_rpm=spool_speed_actual_rpm,
            policy_line_speed_target_mps=policy_line_speed,
            line_speed_command_mps=issued_line_speed,
            line_speed_actual_mps=self._winch_actual_line_speed_mps,
            winch_natural_length_m=self._winch_natural_length_m,
            velocity_command=physical_command,
            policy_action=self.action,
            executed_action=self.executed_action,
            joint_position=self.qj,
            joint_velocity=self.dqj,
            body_gravity_vector=gravity_orientation,
            body_angular_velocity=ang_vel,
            body_linear_velocity=linvel,
            body_linear_acceleration=body_linear_acceleration,
            tether_direction_body=tether_direction_body,
            estimated_foot_contact=foot_contact,
            gait=gait,
            imu_valid=imu_valid,
            tension_sensor_valid=tension_sensor_valid,
            winch_encoder_valid=winch_encoder_valid,
            saturation_flag=saturation_flag,
        )
        self._previous_spool_speed_command_rpm = spool_speed_rpm
        self.policy_step += 1


if __name__ == "__main__":
    config_path = (
        f"{config_hexapod_tethered_prediction.ROOT_DIR}/deploy/deploy_real/"
        "configs/hexapod_tethered_prediction.yaml"
    )
    config = Config(config_path)
    controller = Controller(config)

    time.sleep(1)
    controller.print_initial_joint_positions()
    controller.print_imu_data()
    controller.zero_torque_state()
    enter_policy = controller.move_to_default_pos()
    if enter_policy:
        enter_policy = controller.default_pos_state()

    if enter_policy:
        print("Start main control loop. Press LB to exit.")

    while enter_policy:
        try:
            if controller.gamepad.get_button_lb() == 1:
                break
            if controller.gamepad.get_button_y() == 1:
                create_zero_velocity_cmd(controller.robot)
                if not controller.move_to_default_pos():
                    break
                if not controller.default_pos_state():
                    break
                controller.start_new_training_trajectory()
                continue
            controller.run()
        except KeyboardInterrupt:
            break

    if getattr(controller, "gamepad", None) is not None:
        try:
            controller.gamepad.stop()
        except Exception:
            pass
    if getattr(controller, "logger", None) is not None:
        controller.logger.close()

    print(
        "Entering damping mode to lower the robot safely. "
        "Press Ctrl+C to exit completely."
    )
    try:
        while True:
            create_damping_cmd(controller.robot)
            create_zero_velocity_cmd(controller.robot)
            time.sleep(config.control_dt)
    except KeyboardInterrupt:
        pass
    print("Exit")
