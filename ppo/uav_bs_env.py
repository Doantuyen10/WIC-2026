"""
Base UAV-BS physical & RL environment ported from /home/doantuyen/PPO/uav_bs_ppo.py.

Contains:
- propulsion_power(V): Rotary-wing UAV propulsion power model (Zeng et al., 2019), in Watts.
- snr_a2g(uav_pos, user_pos): Probabilistic LoS/NLoS Air-to-Ground SNR model (Al-Hourani et al.).
- UAVBSEnv: Base Gymnasium environment balancing throughput, max-min fairness, and propulsion energy.
"""

import numpy as np
import gymnasium as gym
from gymnasium import spaces


def propulsion_power(velocity: float) -> float:
    """Rotary-wing UAV propulsion power consumption (Zeng et al., 2019), in Watts."""
    v = float(max(0.0, velocity))
    p0, pi, u_tip, v0 = 79.86, 88.63, 120.0, 4.03
    d0, rho, s, area_disc = 0.6, 1.225, 0.05, 0.503
    blade = p0 * (1.0 + 3.0 * (v ** 2) / (u_tip ** 2))
    induced = pi * np.sqrt(np.sqrt(1.0 + (v ** 4) / (4.0 * (v0 ** 4))) - (v ** 2) / (2.0 * (v0 ** 2)))
    parasite = 0.5 * d0 * rho * s * area_disc * (v ** 3)
    return float(blade + induced + parasite)


def snr_a2g(
    uav_pos: np.ndarray,
    user_pos: np.ndarray,
    pt: float = 0.1,
    noise: float = 1e-12,
    fc: float = 2e9,
    a: float = 9.61,
    b: float = 0.16,
    eta_los: float = 1.0,
    eta_nlos: float = 20.0,
) -> np.ndarray:
    """Linear Air-to-Ground SNR based on Al-Hourani elevation-angle LoS probability."""
    d_vec = uav_pos[None, :] - user_pos  # (K, 3)
    r = np.linalg.norm(d_vec[:, :2], axis=1)
    d = np.maximum(np.linalg.norm(d_vec, axis=1), 1.0)
    theta = np.degrees(np.arctan2(uav_pos[2], np.maximum(r, 1e-6)))
    p_los = 1.0 / (1.0 + a * np.exp(-b * (theta - a)))
    fspl = 20.0 * np.log10(4.0 * np.pi * fc * d / 3e8)
    pl_db = fspl + p_los * eta_los + (1.0 - p_los) * eta_nlos
    return pt * (10.0 ** (-pl_db / 10.0)) / noise


class UAVBSEnv(gym.Env):
    """Original UAV-BS trajectory optimization environment from /home/doantuyen/PPO/uav_bs_ppo.py."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        K: int = 4,
        area: float = 1000.0,
        H: float = 100.0,
        T: int = 200,
        dt: float = 1.0,
        v_max: float = 20.0,
        a_max: float = 5.0,
        bandwidth: float = 1e6,
        battery: float = 40000.0,
        w_rate: float = 1.0,
        w_fair: float = 0.5,
        w_energy: float = 0.5,
        w_bound: float = 0.5,
    ):
        super().__init__()
        self.K, self.area, self.H, self.T, self.dt = K, area, H, T, dt
        self.v_max, self.a_max, self.B, self.E_max = v_max, a_max, bandwidth, battery
        self.w_rate, self.w_fair, self.w_energy, self.w_bound = (
            w_rate,
            w_fair,
            w_energy,
            w_bound,
        )
        self.P_hover = propulsion_power(0.0)

        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        obs_dim = 6 + 3 * self.K
        self.observation_space = spaces.Box(
            -np.inf, np.inf, shape=(obs_dim,), dtype=np.float32
        )

    def _rates(self) -> np.ndarray:
        snr = snr_a2g(self.pos, self.users)
        return np.log2(1.0 + snr)

    def _obs(self) -> np.ndarray:
        rel = (self.users[:, :2] - self.pos[:2]) / self.area
        spec = self._rates()
        return np.concatenate(
            [
                self.pos[:2] / self.area * 2.0 - 1.0,
                self.vel / self.v_max,
                [self.E / self.E_max, 1.0 - self.t / self.T],
                rel.ravel(),
                spec / 10.0,
            ]
        ).astype(np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        self.users = np.column_stack(
            [rng.uniform(0.1, 0.9, (self.K, 2)) * self.area, np.zeros(self.K)]
        )
        self.pos = np.array(
            [
                rng.uniform(0.2, 0.8) * self.area,
                rng.uniform(0.2, 0.8) * self.area,
                self.H,
            ]
        )
        self.vel = np.zeros(2, dtype=np.float64)
        self.E, self.t = self.E_max, 0
        self.bits, self.energy_used = 0.0, 0.0
        return self._obs(), {}

    def step(self, action):
        acc = np.clip(action, -1.0, 1.0) * self.a_max
        self.vel = self.vel + acc * self.dt
        speed = float(np.linalg.norm(self.vel))
        if speed > self.v_max:
            self.vel *= self.v_max / speed
        self.pos[:2] += self.vel * self.dt

        hit = False
        for i in range(2):
            if self.pos[i] < 0.0 or self.pos[i] > self.area:
                self.pos[i] = float(np.clip(self.pos[i], 0.0, self.area))
                self.vel[i] = 0.0
                hit = True

        spec = self._rates()
        rate_k = (self.B / self.K) * spec
        self.bits += float(rate_k.sum() * self.dt)

        v = float(np.linalg.norm(self.vel))
        power = propulsion_power(v)
        self.E -= power * self.dt
        self.energy_used += power * self.dt

        r_rate = float(spec.mean()) / 10.0
        r_fair = float(spec.min()) / 10.0
        r_energy = power / self.P_hover
        reward = (
            self.w_rate * r_rate
            + self.w_fair * r_fair
            - self.w_energy * r_energy
            - self.w_bound * float(hit)
        )

        self.t += 1
        terminated = bool(self.E <= 0.0)
        if terminated:
            reward -= 5.0
        truncated = self.t >= self.T
        info = {
            "bits": self.bits,
            "energy": self.energy_used,
            "EE": self.bits / max(self.energy_used, 1e-9),
        }
        return self._obs(), float(reward), terminated, truncated, info
