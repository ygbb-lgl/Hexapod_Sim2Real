"""CPU inference for the flat Hexapod SuperMimic training checkpoint."""

import numpy as np
import torch
from torch import nn

from .observation import (
  ACTION_DIM,
  ESTIMATOR_INPUT_DIM,
  ESTIMATOR_OUTPUT_DIM,
  OBSERVATION_DIM,
)
from .policy import _copy_prefixed_state

# Mjlab-SuperMimic-Velocity-Flat-Hexapod v4. The HardContact task has its own hash.
_SPEC_HASH = "c13a47d16cbc92e795aa7c6d9348b2b3acd15696318c938d10cb1d1dcb7246f2"


class HexapodSuperMimicPolicy:
  def __init__(self, checkpoint):
    data = torch.load(checkpoint, map_location="cpu", weights_only=True)
    if (
      data.get("format") != "supermimic_stateful_gru_velocity_height_v3"
      or data.get("spec_hash") != _SPEC_HASH
    ):
      raise ValueError(
        "Expected Mjlab-SuperMimic-Velocity-Flat-Hexapod model_*.pt "
        "(check task and version, HardContact is incompatible)"
      )

    state = data["actor"]
    if not all(torch.isfinite(value).all() for value in state.values()):
      raise ValueError("SuperMimic actor contains NaN or infinity")
    self.mean = state["frame_normalizer.mean"]
    var = state["frame_normalizer.var"]
    if (
      self.mean.shape != (OBSERVATION_DIM,)
      or var.shape != self.mean.shape
      or (var < 0).any()
      or state["frame_normalizer.count"] <= 0
    ):
      raise ValueError("Invalid SuperMimic observation statistics")
    self.std = var.sqrt() + 1e-6

    self.gru = nn.GRU(ESTIMATOR_INPUT_DIM, 128, batch_first=True)
    self.estimator_head = nn.Linear(128, ESTIMATOR_OUTPUT_DIM)
    self.actor = nn.Sequential(
      nn.Linear(OBSERVATION_DIM + ESTIMATOR_OUTPUT_DIM, 512),
      nn.ELU(),
      nn.Linear(512, 256),
      nn.ELU(),
      nn.Linear(256, 128),
      nn.ELU(),
      nn.Linear(128, ACTION_DIM),
    )
    _copy_prefixed_state(self.gru, state, "gru.")
    _copy_prefixed_state(self.estimator_head, state, "estimator_head.")
    _copy_prefixed_state(self.actor, state, "actor.network.")
    self.gru.eval()
    self.estimator_head.eval()
    self.actor.eval()
    self.reset()

  def reset(self):
    self.hidden = torch.zeros(1, 1, self.gru.hidden_size)
    self.last_estimate = None

  @torch.inference_mode()
  def predict(self, observation):
    obs = np.asarray(observation, dtype=np.float32)
    if obs.shape != (OBSERVATION_DIM,) or not np.isfinite(obs).all():
      raise ValueError("Expected 63 finite observation values")
    frame = ((torch.from_numpy(obs) - self.mean) / self.std).clamp(-10.0, 10.0)
    frame = frame.unsqueeze(0)
    _, hidden = self.gru(frame[:, None, :ESTIMATOR_INPUT_DIM], self.hidden)
    estimate = self.estimator_head(hidden[-1])
    action = self.actor(torch.cat((frame, estimate), dim=-1))
    if not all(torch.isfinite(x).all() for x in (hidden, estimate, action)):
      raise RuntimeError("SuperMimic inference produced NaN or infinity")
    self.hidden = hidden
    self.last_estimate = estimate[0].numpy()
    return action[0].numpy()

  def warm_up(self, steps=10):
    try:
      observation = np.zeros(OBSERVATION_DIM, dtype=np.float32)
      for _ in range(steps):
        self.predict(observation)
    finally:
      self.reset()
