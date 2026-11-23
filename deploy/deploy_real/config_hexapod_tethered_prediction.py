from pathlib import Path

import numpy as np
import yaml

ROOT_DIR = str(Path(__file__).resolve().parents[2])

HISTORY_LENGTH = 8
TERM_WIDTHS = (3, 3, 18, 18, 19, 3, 1, 3, 1, 1, 6, 2, 1)
FRAME_DIM = sum(TERM_WIDTHS)
OBSERVATION_DIM = HISTORY_LENGTH * FRAME_DIM
LEG_ACTION_DIM = 18
ACTION_DIM = 19


class Config:
    def __init__(self, file_path) -> None:
        with open(file_path, "r", encoding="utf-8") as f:
            config = yaml.load(f, Loader=yaml.FullLoader)

        self.control_dt = float(config["control_dt"])
        self.physics_dt = float(config["physics_dt"])

        self.ang_vel = float(config["ang_vel_scale"])
        self.dof_pos = float(config["dof_pos_scale"])
        self.dof_vel = float(config["dof_vel_scale"])
        self.lin_vel = float(config["lin_vel_scale"])

        self.joint2motor_idx = config["joint2motor_idx"]
        self.policy_path = config["policy_path"].replace("{ROOT_DIR}", ROOT_DIR)
        self.default_angles = np.asarray(config["default_angles"], dtype=np.float32)
        self.command_scale = np.asarray(config["command_scale"], dtype=np.float32)
        self.action_scale = float(config["action_scale"])

        self.num_leggeds_actions = int(config["num_leggeds_actions"])
        self.num_actions = int(config["num_actions"])
        self.num_obs = int(config["num_obs"])
        self.history_length = int(config["history_length"])
        self.frame_dim = int(config["frame_dim"])

        prediction = config["prediction"]
        self.policy_device = str(prediction.get("policy_device", "cpu"))
        self.joint_action_clip = float(prediction["joint_action_clip"])
        self.cable_action_range = np.asarray(
            prediction["cable_action_range"], dtype=np.float32
        )
        self.gait_cycle_time = float(prediction["gait_cycle_time"])
        self.command_threshold = float(prediction["command_threshold"])

        # Historical key name; CableArmYawSensor expects radians here.
        self.offset_deg = float(config["offset_deg"])

        self.winch_radius_m = float(config["winch_radius_m"])
        self.winch_gear_ratio = float(config["winch_gear_ratio"])
        self.winch_initial_length_m = float(config["winch_initial_length_m"])
        self.winch_min_length_m = float(config["winch_min_length_m"])
        self.winch_max_length_m = float(config["winch_max_length_m"])
        self.winch_max_line_speed_mps = float(config["winch_max_line_speed_mps"])
        self.winch_response_time_s = float(config["winch_response_time_s"])
        self.winch_acceleration_limit_mps2 = float(
            config["winch_acceleration_limit_mps2"]
        )
        self.winch_payout_sign_from_motor = float(
            config["winch_payout_sign_from_motor"]
        )
        self.winch_max_motor_rpm = float(config["winch_max_motor_rpm"])

        self._validate()

    def _validate(self) -> None:
        if self.num_obs != OBSERVATION_DIM:
            raise ValueError(
                f"num_obs must be {OBSERVATION_DIM}, got {self.num_obs}"
            )
        if self.history_length != HISTORY_LENGTH:
            raise ValueError(
                f"history_length must be {HISTORY_LENGTH}, got {self.history_length}"
            )
        if self.frame_dim != FRAME_DIM:
            raise ValueError(f"frame_dim must be {FRAME_DIM}, got {self.frame_dim}")
        if self.num_actions != ACTION_DIM:
            raise ValueError(
                f"num_actions must be {ACTION_DIM}, got {self.num_actions}"
            )
        if self.num_leggeds_actions != LEG_ACTION_DIM:
            raise ValueError(
                f"num_leggeds_actions must be {LEG_ACTION_DIM}, "
                f"got {self.num_leggeds_actions}"
            )
        if len(self.joint2motor_idx) != LEG_ACTION_DIM:
            raise ValueError("joint2motor_idx must contain 18 motor IDs")
        if self.default_angles.shape != (LEG_ACTION_DIM,):
            raise ValueError("default_angles must contain 18 values")
        if self.command_scale.shape != (3,):
            raise ValueError("command_scale must contain [vx, vy, wz]")
        if self.cable_action_range.shape != (2,) or not np.allclose(
            self.cable_action_range, [-1.0, 1.0]
        ):
            raise ValueError("prediction.cable_action_range must be [-1.0, 1.0]")
        if not np.isclose(
            self.control_dt / self.physics_dt,
            round(self.control_dt / self.physics_dt),
        ):
            raise ValueError("control_dt must contain an integer number of physics steps")
        positive = (
            self.control_dt,
            self.physics_dt,
            self.action_scale,
            self.joint_action_clip,
            self.gait_cycle_time,
            self.winch_radius_m,
            self.winch_gear_ratio,
            self.winch_max_line_speed_mps,
            self.winch_response_time_s,
            self.winch_acceleration_limit_mps2,
            self.winch_max_motor_rpm,
        )
        if not all(np.isfinite(value) and value > 0.0 for value in positive):
            raise ValueError("control, policy, gait and winch parameters must be positive")
        if not (
            0.0 < self.winch_min_length_m < self.winch_max_length_m
            and self.winch_min_length_m
            <= self.winch_initial_length_m
            <= self.winch_max_length_m
        ):
            raise ValueError("winch_initial_length_m must lie inside min/max length")
        if self.winch_payout_sign_from_motor not in (-1.0, 1.0):
            raise ValueError("winch_payout_sign_from_motor must be -1 or +1")
