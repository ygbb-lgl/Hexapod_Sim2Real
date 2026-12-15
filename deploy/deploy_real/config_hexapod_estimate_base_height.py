from pathlib import Path

import numpy as np
import yaml

from hexapod_estimate_utils import ACTION_DIM, OBSERVATION_DIM

ROOT_DIR = str(Path(__file__).resolve().parents[2])


class Config:
    def __init__(self, file_path) -> None:
        with open(file_path, "r") as f:
            config = yaml.load(f, Loader=yaml.FullLoader)

            self.control_dt = config["control_dt"]

            self.ang_vel = config["ang_vel_scale"]
            self.dof_pos = config["dof_pos_scale"]
            self.dof_vel = config["dof_vel_scale"]
            self.lin_vel = config["lin_vel_scale"]

            self.joint2motor_idx = config["joint2motor_idx"]
            self.motor_directions = np.array(config["motor_directions"], dtype=np.float32)

            self.policy_path = config["policy_path"].replace("{ROOT_DIR}", ROOT_DIR)

            self.default_angles = np.array(config["default_angles"], dtype=np.float32)

            self.command_scale = config["command_scale"]
            self.action_scale = config["action_scale"]

            self.num_actions = config["num_actions"]
            self.num_obs = config["num_obs"]

            if self.num_obs != OBSERVATION_DIM or self.num_actions != ACTION_DIM:
                raise ValueError("Expected 63 observations and 18 actions")
