#!/usr/bin/env python3
"""Convert the MJLab tethered-prediction Actor checkpoint to TorchScript."""

import os
import tempfile
from pathlib import Path

import torch
from torch import nn

CHECKPOINT_PATH = Path(
    "/home/lgl/Hexapod_Sim2Real/deploy/pre_train/"
    "hexapod_tethered_speed_pre/slope/1119/model_14500.pt"
)
POLICY_OUTPUT_PATH = Path(
    "/home/lgl/Hexapod_Sim2Real/deploy/pre_train/"
    "hexapod_tethered_speed_pre/slope/1119/policy_14500.pt"
)

HISTORY_LENGTH = 8
TERM_WIDTHS = (3, 3, 18, 18, 19, 3, 1, 3, 1, 1, 6, 2, 1)
OBSERVATION_DIM = HISTORY_LENGTH * sum(TERM_WIDTHS)
ACTION_DIM = 19
OVERWRITE_OUTPUT = True
VALIDATION_STEPS = 12
VALIDATION_SEED = 20261120
VALIDATION_ATOL = 1.0e-6
VALIDATION_RTOL = 1.0e-5


class InteractionEncoder(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.widths = list(TERM_WIDTHS)
        self.history = HISTORY_LENGTH
        self.dt = 0.02
        self.body_input = nn.Sequential(nn.Linear(71, 128), nn.ELU())
        self.body = nn.GRU(128, 128, batch_first=True)
        self.tether = nn.GRU(14, 64, batch_first=True)
        self.estimator = nn.Linear(128, 9)
        self.fusion = nn.Sequential(nn.Linear(192, 128), nn.ELU())
        self.shared = nn.Sequential(
            nn.Linear(147, 256),
            nn.ELU(),
            nn.Linear(256, 256),
            nn.ELU(),
        )
        self.tether_head = nn.Linear(256, 4)
        self.body_head = nn.Linear(256, 4)

    def encode(
        self, body: torch.Tensor, tether: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor]:
        _, body_hidden = self.body(self.body_input(body))
        _, tether_hidden = self.tether(tether)
        fusion = self.fusion(
            torch.cat((body_hidden[0], tether_hidden[0]), dim=-1)
        )
        return fusion, self.estimator(body_hidden[0])

    def forward(self, observation: torch.Tensor) -> torch.Tensor:
        parts = observation.split(
            [width * self.history for width in self.widths], dim=-1
        )
        gyro = parts[0].reshape(observation.size(0), self.history, -1)
        gravity = parts[1].reshape(observation.size(0), self.history, -1)
        joint_pos = parts[2].reshape(observation.size(0), self.history, -1)
        joint_vel = parts[3].reshape(observation.size(0), self.history, -1)
        action = parts[4].reshape(observation.size(0), self.history, -1)
        command = parts[5].reshape(observation.size(0), self.history, -1)
        tension = parts[6].reshape(observation.size(0), self.history, -1)
        direction = parts[7].reshape(observation.size(0), self.history, -1)
        speed = parts[8].reshape(observation.size(0), self.history, -1)
        length = parts[9].reshape(observation.size(0), self.history, -1)
        feet = parts[10].reshape(observation.size(0), self.history, -1)
        phase = parts[11].reshape(observation.size(0), self.history, -1)
        valid = parts[12].reshape(observation.size(0), self.history, -1)

        body = torch.cat(
            (
                gyro * 0.25,
                gravity,
                joint_pos,
                joint_vel * 0.05,
                action[:, :, :18],
                command,
                feet,
                phase,
            ),
            dim=-1,
        )
        measured = torch.cat((tension / 50.0, direction), dim=-1)
        rate = measured.diff(dim=1) / self.dt
        tether = torch.cat(
            (
                measured[:, 1:],
                rate * 0.1,
                speed[:, 1:],
                length[:, 1:] * 0.1,
                action[:, 1:, 18:],
                gyro[:, 1:] * 0.25,
            ),
            dim=-1,
        )
        previous, _ = self.encode(body[:, 1:-1], tether[:, :-1])
        current, estimate = self.encode(body[:, 2:], tether[:, 1:])
        shared = self.shared(torch.cat((previous, action[:, -1]), dim=-1))
        mask = valid[:, -1]
        prediction = torch.cat(
            (self.tether_head(shared), self.body_head(shared)), dim=-1
        ) * mask
        residual = (measured[:, -1] - prediction[:, :4]) * mask
        return torch.cat(
            (current, estimate, prediction, residual, gyro[:, -1] * 0.25),
            dim=-1,
        )


class PredictionPolicy(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.encoder = InteractionEncoder()
        self.mlp = nn.Sequential(
            nn.Linear(152, 512),
            nn.ELU(),
            nn.Linear(512, 256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.ELU(),
            nn.Linear(128, ACTION_DIM),
        )

    def forward(self, observation: torch.Tensor) -> torch.Tensor:
        return self.mlp(self.encoder(observation))


def build_policy(actor_state: dict[str, torch.Tensor]) -> PredictionPolicy:
    policy = PredictionPolicy()
    expected = policy.state_dict()
    missing = sorted(set(expected) - set(actor_state))
    mismatched = sorted(
        key
        for key, value in expected.items()
        if key in actor_state and tuple(actor_state[key].shape) != tuple(value.shape)
    )
    if missing or mismatched:
        raise RuntimeError(
            "Checkpoint does not match hexapod_tethered_prediction: "
            f"missing={missing}, shape_mismatch={mismatched}"
        )
    policy.load_state_dict(
        {key: actor_state[key].detach().float() for key in expected}, strict=True
    )
    return policy.eval()


def validate_export(
    eager: PredictionPolicy, scripted_path: Path
) -> float:
    scripted = torch.jit.load(str(scripted_path), map_location="cpu").eval()
    generator = torch.Generator(device="cpu").manual_seed(VALIDATION_SEED)
    inputs = [torch.zeros(1, OBSERVATION_DIM)]
    inputs.extend(
        torch.randn(1, OBSERVATION_DIM, generator=generator)
        for _ in range(VALIDATION_STEPS - 1)
    )
    max_abs_error = 0.0
    with torch.inference_mode():
        for frame, observation in enumerate(inputs):
            expected = eager(observation)
            actual = scripted(observation)
            if tuple(actual.shape) != (1, ACTION_DIM):
                raise RuntimeError(
                    f"JIT frame {frame} returned {tuple(actual.shape)}, "
                    f"expected (1, {ACTION_DIM})"
                )
            error = float(torch.max(torch.abs(expected - actual)).item())
            max_abs_error = max(max_abs_error, error)
            try:
                torch.testing.assert_close(
                    actual,
                    expected,
                    atol=VALIDATION_ATOL,
                    rtol=VALIDATION_RTOL,
                )
            except AssertionError as exc:
                raise RuntimeError(
                    f"JIT mismatch at frame {frame}; max_abs_error={error:.3e}"
                ) from exc
    return max_abs_error


def main() -> None:
    checkpoint_path = CHECKPOINT_PATH.expanduser().resolve()
    output_path = POLICY_OUTPUT_PATH.expanduser().resolve()
    if not checkpoint_path.is_file():
        raise FileNotFoundError(f"Checkpoint does not exist: {checkpoint_path}")
    if checkpoint_path == output_path:
        raise ValueError("Checkpoint and output paths must be different")
    if output_path.exists() and not OVERWRITE_OUTPUT:
        raise FileExistsError(f"Output already exists: {output_path}")

    print(f"Loading checkpoint from: {checkpoint_path}")
    checkpoint = torch.load(checkpoint_path, map_location="cpu", weights_only=False)
    actor_state = checkpoint.get("actor_state_dict")
    if not isinstance(actor_state, dict):
        raise RuntimeError("Checkpoint has no actor_state_dict")
    policy = build_policy(actor_state)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            prefix=f".{output_path.stem}.",
            suffix=".tmp.pt",
            dir=output_path.parent,
            delete=False,
        ) as temporary_file:
            temporary_path = Path(temporary_file.name)
        scripted = torch.jit.script(policy)
        torch.jit.save(scripted, str(temporary_path))
        max_abs_error = validate_export(policy, temporary_path)
        os.replace(temporary_path, output_path)
        output_path.chmod(0o644)
        temporary_path = None
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)

    print(
        f"Validation passed over {VALIDATION_STEPS} inputs; "
        f"max_abs_error={max_abs_error:.3e}"
    )
    print(f"Saved JIT model to: {output_path}")


if __name__ == "__main__":
    main()
