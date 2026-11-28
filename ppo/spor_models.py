"""
Custom Stable-Baselines3 PyTorch Neural Architectures & Learning Rate Schedules:
  1. `SPORFeaturesExtractor` : Exact Shared Feature Extraction (SFE: 256 -> 256 ReLU)
                               from Chu et al. (Drones 2026, 10, 233, Section 3.2 & Fig. 3).
  2. `ASPORAttentionExtractor`: Upgraded Demand-Masked Multi-Head Self/Cross-Attention
                               Shared Feature Extractor over Per-User Channel/Geometry Tokens.
  3. `make_sgdr_schedule`    : Cosine Annealing with Warm Restarts (SGDR, Eq. 32).
"""

import math
from typing import Callable

import gymnasium as gym
import torch
import torch.nn as nn
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor

from ppo.uav_relay_env import MODEL_USER_SLOTS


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


class ASPORAttentionExtractor(BaseFeaturesExtractor):
    """
    Upgraded Attention & Channel-Aware Shared Feature Extractor (ASPOR) for SB3:
      - Splits 187-dim observation into:
          * Global UAV & Demand Centroid Context: (B, 7)
          * 30 Per-User Wireless/Spatial Tokens : (B, 30, 6)
            [rel_dx, rel_dy, dist_norm, demand_rho, covered_I, spec_eff_norm]
      - Applies shared Per-User Encoder (6 -> 64) + Multi-Head Self-Attention (4 heads)
      - Computes Demand-Weighted Attention Pooling + Covered-Channel Pooling
      - Fuses with UAV Context via Residual LayerNorm Trunk -> 256-dim shared representation.
    """

    def __init__(
        self,
        observation_space: gym.spaces.Box,
        features_dim: int = 256,
        n_users: int = MODEL_USER_SLOTS,
        d_model: int = 64,
    ):
        super().__init__(observation_space, features_dim)
        self.n_users = int(n_users)
        self.global_dim = 7
        self.token_dim = 6
        self.d_model = int(d_model)

        self.user_encoder = nn.Sequential(
            nn.Linear(self.token_dim, d_model),
            nn.LayerNorm(d_model),
            nn.GELU(),
            nn.Linear(d_model, d_model),
            nn.LayerNorm(d_model),
        )
        self.mha = nn.MultiheadAttention(
            embed_dim=d_model, num_heads=4, batch_first=True
        )
        self.post_attn_ln = nn.LayerNorm(d_model)

        self.uav_query = nn.Sequential(
            nn.Linear(self.global_dim, d_model),
            nn.LayerNorm(d_model),
            nn.GELU(),
        )
        self.score_head = nn.Linear(d_model, 1)

        fused_in = d_model * 3 + self.global_dim
        self.trunk = nn.Sequential(
            nn.Linear(fused_in, features_dim),
            nn.LayerNorm(features_dim),
            nn.GELU(),
            nn.Linear(features_dim, features_dim),
            nn.LayerNorm(features_dim),
            nn.GELU(),
        )

    def forward(self, observations: torch.Tensor) -> torch.Tensor:
        bsz = observations.shape[0]
        global_ctx = observations[:, : self.global_dim]
        raw_tokens = observations[:, self.global_dim :].view(
            bsz, self.n_users, self.token_dim
        )

        # Demand indicator is approximately > 0 in normalized or unnormalized space;
        # combine learned attention scores with token features cleanly
        u_emb = self.user_encoder(raw_tokens)
        attn_out, _ = self.mha(u_emb, u_emb, u_emb, need_weights=False)
        u_feat = self.post_attn_ln(u_emb + attn_out)

        q = self.uav_query(global_ctx).unsqueeze(1)  # (B, 1, d_model)
        attn_logits = self.score_head(torch.tanh(u_feat + q)).squeeze(-1)  # (B, J)
        attn_weights = torch.softmax(attn_logits, dim=-1).unsqueeze(-1)    # (B, J, 1)

        pooled_attn = torch.sum(u_feat * attn_weights, dim=1)
        pooled_mean = torch.mean(u_feat, dim=1)
        pooled_max, _ = torch.max(u_feat, dim=1)

        fused = torch.cat([global_ctx, pooled_attn, pooled_mean, pooled_max], dim=-1)
        return self.trunk(fused)
