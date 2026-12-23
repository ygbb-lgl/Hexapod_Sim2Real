"""CPU inference for the flat Hexapod SuperMimic training checkpoint."""

import numpy as np
import torch
from torch import nn

from .observation import (
  ACTION_DIM,
  ESTIMATOR_INPUT_DIM,
  OBSERVATION_DIM,
)
from .policy import _copy_prefixed_state

# Differentiable-contact Hexapod with [vx, vy, vz, base_height].
_MODEL_ID = "supermimic_stateful_gru_velocity_base_height_v4"
_SPEC_HASH = "ad49652050e00542688380da2916d3b8331856f0148e6392820806374910d176"
_ESTIMATOR_DIM = 4


class HexapodSuperMimicPolicy:
  def __init__(self, checkpoint):
    data = torch.load(checkpoint, map_location="cpu", weights_only=True)
    if data.get("format") != _MODEL_ID or data.get("spec_hash") != _SPEC_HASH:
      raise ValueError(
        "Expected a 4-output base_height checkpoint from "
        "Mjlab-SuperMimic-Velocity-Flat-Hexapod"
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

    self.gru = nn.GRUCell(ESTIMATOR_INPUT_DIM, 128)
    self.estimator_head = nn.Linear(128, _ESTIMATOR_DIM)
    self.actor = nn.Sequential(
      nn.Linear(OBSERVATION_DIM + _ESTIMATOR_DIM, 512),
      nn.ELU(),
      nn.Linear(512, 256),
      nn.ELU(),
      nn.Linear(256, 128),
      nn.ELU(),
      nn.Linear(128, ACTION_DIM),
    )
    # A single control tick uses the one layer of the training GRU.
    self.gru.load_state_dict(
      {
        key[4:].removesuffix("_l0"): value
        for key, value in state.items()
        if key.startswith("gru.")
      }
    )
    _copy_prefixed_state(self.estimator_head, state, "estimator_head.")
    _copy_prefixed_state(self.actor, state, "actor.network.")
    self.gru.eval()
    self.estimator_head.eval()
    self.actor.eval()
    self.reset()

  def reset(self):
    self.hidden = torch.zeros(1, self.gru.hidden_size)
    self.last_estimate = None

  @torch.inference_mode()
  def predict(self, observation):
    obs = np.asarray(observation, dtype=np.float32)
    if obs.shape != (OBSERVATION_DIM,) or not np.isfinite(obs).all():
      raise ValueError("Expected 63 finite observation values")
    frame = (torch.from_numpy(obs) - self.mean).div_(self.std).clamp_(-10.0, 10.0)
    frame = frame.unsqueeze(0)
    hidden = self.gru(frame[:, :ESTIMATOR_INPUT_DIM], self.hidden)
    estimate = self.estimator_head(hidden)
    action = self.actor(torch.cat((frame, estimate), dim=-1))
    action = action[0].numpy()
    estimate = estimate[0].numpy()
    if not (
      np.isfinite(hidden.numpy()).all()
      and np.isfinite(estimate).all()
      and np.isfinite(action).all()
    ):
      raise RuntimeError("SuperMimic inference produced NaN or infinity")
    self.hidden = hidden
    self.last_estimate = estimate
    return action

  def warm_up(self, steps=10):
    try:
      observation = np.zeros(OBSERVATION_DIM, dtype=np.float32)
      for _ in range(steps):
        self.predict(observation)
    finally:
      self.reset()
