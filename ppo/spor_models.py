"""
Custom Stable-Baselines3 PyTorch Neural Architectures & Learning Rate Schedules:
  1. `SPORFeaturesExtractor` : Shared Feature Extraction (SFE: 256 -> 256 ReLU)
                               for 5G NR UAV-BS trajectory & resource optimization.
  2. `make_sgdr_schedule`    : Cosine Annealing with Warm Restarts (SGDR).
"""

import math
from typing import Callable

import gymnasium as gym
import torch
import torch.nn as nn
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor


def make_sgdr_schedule(
    lr_max: float = 3e-4,
    lr_min: float = 3e-5,
    n_cycles: int = 3,
) -> Callable[[float], float]:
    """
    Cosine Annealing with Warm Restarts (SGDR - Eq. 32 of Chu et al., 2026):
      eta_t = eta_min + 0.5 * (eta_max - eta_min) * (1 + cos(pi * T_cur / T_i))
    SB3 passes `progress_remaining` decreasing linearly from 1.0 -> 0.0.
    """

    def _schedule(progress_remaining: float) -> float:
        elapsed = float(max(0.0, min(1.0 - progress_remaining, 0.999999)))
        cycle_len = 1.0 / float(max(1, n_cycles))
        t_cur = (elapsed % cycle_len) / cycle_len
        return lr_min + 0.5 * (lr_max - lr_min) * (1.0 + math.cos(math.pi * t_cur))

    return _schedule


class SPORFeaturesExtractor(BaseFeaturesExtractor):
    """
    Exact SFE module from Section 3.2 (page 13) of Chu et al. (Drones 2026, 10, 233):
      h1 = ReLU(W1 * s + b1),  W1 in R^{256 x d_s}
      h2 = ReLU(W2 * h1 + b2), W2 in R^{256 x 256}
    Shared between Actor (256 -> 128) and Critic (256 -> 128).
    """

    def __init__(self, observation_space: gym.spaces.Box, features_dim: int = 256):
        super().__init__(observation_space, features_dim)
        in_dim = int(observation_space.shape[0])
        self.sfe = nn.Sequential(
            nn.Linear(in_dim, features_dim),
            nn.ReLU(),
            nn.Linear(features_dim, features_dim),
            nn.ReLU(),
        )

    def forward(self, observations: torch.Tensor) -> torch.Tensor:
        return self.sfe(observations)
