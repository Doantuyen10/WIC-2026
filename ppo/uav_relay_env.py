"""
UAV-Assisted Emergency Communication Network Environment (Gymnasium + NS-3 Twin).

Implements the full mathematical model of Chu et al. (Drones 2026, 10, 233):
  - 3D Operational Area : 2000 m x 2000 m x 200 m, UAV altitude h in [50, 100] m, v_max = 15 m/s
  - Gazebo 3D Mapping   : 200 m x 200 m ([-100, 100]^2 m, scale 1:10; gz_z = h / 5 in [10, 20] m)
  - User Mobility       : 2D Maxwell-Boltzmann velocity distribution + boundary reflection (Eqs. 1-3)
  - Service Demand      : Discrete-time Poisson arrival (prob P_i) + Uniform duration U{T_min, T_max}
  - A2G Channel         : Probabilistic LoS/NLoS (eta=9.61, varsigma=0.16) + Gaussian shadowing (Eqs. 5-10)
  - OFDMA Resource Alloc: Bandwidth B = 10 MHz, Pt = 0.5 W, noise = -105 dBm, SNR threshold delta = 15 dB
  - Multi-Objective Rew : r_t = k1 * r_dtr + k2 * r_ser - k3 * r_dis (Eqs. 18-21)

Provides two 100%-compatible Gymnasium environments sharing the exact same underlying
physical & wireless simulator (`EmergencyWirelessCore`) so comparisons are strictly fair:
  1. `BaselineEmergencyEnv` : Raw (3 + 3*J)-dim state & (3 + 2*J)-dim hybrid action (used by SPOR, PPO, DDPG)
  2. `ASPOREmergencyEnv`    : Channel/Geometry per-user token state (7 + 6*J) & conflict-free
                              channel-guided OFDMA action (3 + J) (used by proposed ASPOR).
"""

import math
from typing import Dict, Optional, Tuple

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from ppo.uav_bs_env import propulsion_power

CONTRACT = "uav_emergency_aspor_sb3_v2"

# Wireless Domain Constants (Table 2 of Chu et al., Drones 2026, 10, 233)
AREA_SIZE_M = 2000.0
H_MIN_M = 50.0
H_MAX_M = 100.0
V_MAX_MPS = 15.0
SLOT_DT_S = 2.0
EPISODE_STEPS = 100          # 100 slots * 2.0s = 200s mission per episode
POLICY_DT = 0.5              # ROS 2 closed-loop control update period (2 Hz)

DEFAULT_NUM_USERS = 30
MODEL_USER_SLOTS = 30
USER_V_RMS_MPS = 2.2         # Maxwell-Boltzmann RMS speed per axis
DEFAULT_DEMAND_PROB = 0.5    # P_i = 0.5 (Table 2)
T_SERVICE_MIN = 2
T_SERVICE_MAX = 6

# RF & OFDMA Parameters (Table 2 & Eqs. 5-15)
TX_POWER_W = 0.5
TX_POWER_DBM = 10.0 * math.log10(TX_POWER_W / 1e-3)   # 26.9897 dBm
BANDWIDTH_HZ = 10.0e6
BANDWIDTH_MHZ = 10.0
NOISE_DBM = -105.0
SNR_THRESHOLD_DB = 15.0
ENV_ETA = 9.61
ENV_VARSIGMA = 0.16
ALPHA_LOS_DB = 39.44
ALPHA_NLOS_DB = 58.44
BETA_LOS = 20.0
BETA_NLOS = 20.0
SHADOW_STD_DB = 1.0
SNR_MAX_REF_DB = 27.0
SPEC_EFF_REF = math.log2(1.0 + 10.0 ** (SNR_MAX_REF_DB / 10.0))  # ~8.972 bps/Hz
D_MAX_PENALTY_M = 1600.0

# Reward weights (k1 + k2 + k3 = 1.0, Eq. 18)
K1_DTR = 0.40
K2_SER = 0.40
K3_DIS = 0.20

# Initial UAV takeoff / Fixed-Position (FP) benchmark coordinates:
# Emergency Command Helipad at Gazebo (-65, -65, 15m) <-> Wireless (350, 350, 75m)
INITIAL_UAV_POS = np.array([350.0, 350.0, 75.0], dtype=np.float64)
E_MAX_JOULES = 40000.0


def wireless_to_gazebo(wx: float, wy: float, wh: float) -> Tuple[float, float, float]:
    """Map [0, 2000]x[0, 2000]x[50, 100] wireless coords to Gazebo [-100, 100]x[-100, 100]x[10, 20] m."""
    gx = (float(wx) / 10.0) - 100.0
    gy = (float(wy) / 10.0) - 100.0
    gz = max(0.34, float(wh) / 5.0)
    return gx, gy, gz


def gazebo_to_wireless(gx: float, gy: float, gz: float) -> Tuple[float, float, float]:
    """Map Gazebo 3D pose back to [0, 2000]x[0, 2000]x[0, 200] m wireless domain."""
    wx = float(np.clip((gx + 100.0) * 10.0, 0.0, AREA_SIZE_M))
    wy = float(np.clip((gy + 100.0) * 10.0, 0.0, AREA_SIZE_M))
    wh = float(np.clip(gz * 5.0, 5.0, 200.0))
    return wx, wy, wh


def compute_a2g_channel(
    uav_pos: np.ndarray,
    user_xy: np.ndarray,
    rng: Optional[np.random.Generator] = None,
    shadow_std_db: float = SHADOW_STD_DB,
) -> Dict[str, np.ndarray]:
    """
    Exact Python twin of AlHouraniEmergencyLossModel in ns3_sim/uav_iot_ns3_server.cc (Eqs. 5-10).
    """
    uav_pos = np.asarray(uav_pos, dtype=np.float64)
    user_xy = np.asarray(user_xy, dtype=np.float64)
    dx = uav_pos[0] - user_xy[:, 0]
    dy = uav_pos[1] - user_xy[:, 1]
    horiz_d = np.hypot(dx, dy)
    h = max(1.0, float(uav_pos[2]))
    d3d = np.maximum(1.0, np.sqrt(dx * dx + dy * dy + h * h))

    sin_phi = np.clip(h / np.maximum(d3d, h), 0.0, 1.0)
    phi_deg = np.degrees(np.arcsin(sin_phi))
    p_los = 1.0 / (1.0 + ENV_ETA * np.exp(-ENV_VARSIGMA * (phi_deg - ENV_ETA)))
    p_nlos = 1.0 - p_los

    log_d = np.log10(d3d)
    if rng is not None and shadow_std_db > 0.0:
        g_shadow = rng.normal(0.0, shadow_std_db, size=len(d3d))
    else:
        g_shadow = np.zeros(len(d3d), dtype=np.float64)

    l_los = ALPHA_LOS_DB + BETA_LOS * log_d + g_shadow
    l_nlos = ALPHA_NLOS_DB + BETA_NLOS * log_d + g_shadow
    l_avg = p_los * l_los + p_nlos * l_nlos

    rx_dbm = TX_POWER_DBM - l_avg
    snr_db = rx_dbm - NOISE_DBM
    snr_lin = np.power(10.0, np.clip(snr_db, -20.0, 60.0) / 10.0)
    spec_eff = np.log2(1.0 + snr_lin)
    covered = (snr_db >= SNR_THRESHOLD_DB).astype(np.float64)

    return {
        "horiz_dist_m": horiz_d,
        "dist_3d_m": d3d,
        "p_los": p_los,
        "rx_dbm": rx_dbm,
        "snr_db": snr_db,
        "spec_eff": spec_eff,
        "covered": covered,
    }


class EmergencyWirelessCore:
    """Shared stochastic emergency wireless environment core (Section 2 & 3.1)."""

    def __init__(
        self,
        num_users: int = DEFAULT_NUM_USERS,
        demand_prob: float = DEFAULT_DEMAND_PROB,
        v_rms: float = USER_V_RMS_MPS,
        shadow_std_db: float = SHADOW_STD_DB,
        episode_steps: int = EPISODE_STEPS,
        dt: float = SLOT_DT_S,
        randomize_start: bool = False,
    ):
        self.num_users = int(num_users)
        self.demand_prob = float(demand_prob)
        self.v_rms = float(v_rms)
        self.shadow_std_db = float(shadow_std_db)
        self.T = int(episode_steps)
        self.dt = float(dt)
        self.randomize_start = bool(randomize_start)

        self.rng = np.random.default_rng(42)
        self.uav_pos = INITIAL_UAV_POS.copy()
        self.uav_vel = np.zeros(3, dtype=np.float64)
        self.user_xy = np.zeros((self.num_users, 2), dtype=np.float64)
        self.user_vel = np.zeros((self.num_users, 2), dtype=np.float64)
        self.demands = np.zeros(self.num_users, dtype=np.int32)
        self.rem_slots = np.zeros(self.num_users, dtype=np.int32)
        self.last_channel: Dict[str, np.ndarray] = {}

        self.t = 0
        self.E = E_MAX_JOULES
        self.energy_used = 0.0
        self.total_bits = 0.0

    def reset(self, seed: Optional[int] = None, options: Optional[dict] = None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)

        if options and "num_users" in options:
            self.num_users = int(options["num_users"])
        if options and "demand_prob" in options:
            self.demand_prob = float(options["demand_prob"])

        self.uav_pos = INITIAL_UAV_POS.copy()
        if self.randomize_start:
            self.uav_pos[0] = float(np.clip(self.uav_pos[0] + self.rng.uniform(-120.0, 250.0), 100.0, 1900.0))
            self.uav_pos[1] = float(np.clip(self.uav_pos[1] + self.rng.uniform(-120.0, 250.0), 100.0, 1900.0))
            self.uav_pos[2] = float(self.rng.uniform(H_MIN_M, H_MAX_M))
        if options and "uav_pos" in options:
            self.uav_pos = np.asarray(options["uav_pos"], dtype=np.float64).copy()

        self.uav_vel = np.zeros(3, dtype=np.float64)

        # Users distributed across the 2000m x 2000m post-disaster area (with slight urban clustering + uniform spread)
        self.user_xy = self.rng.uniform(80.0, AREA_SIZE_M - 80.0, size=(self.num_users, 2))
        # Maxwell-Boltzmann initial velocities: v_x, v_y ~ N(0, v_rms^2) (Eqs. 2-3)
        self.user_vel = self.rng.normal(0.0, self.v_rms, size=(self.num_users, 2))

        # Initialize stationary Poisson/Uniform service demand states
        mean_dur = 0.5 * (T_SERVICE_MIN + T_SERVICE_MAX)
        p_stationary = (self.demand_prob * mean_dur) / (1.0 + self.demand_prob * (mean_dur - 1.0))
        self.demands = (self.rng.random(self.num_users) < p_stationary).astype(np.int32)
        self.rem_slots = np.where(
            self.demands == 1,
            self.rng.integers(1, T_SERVICE_MAX + 1, size=self.num_users),
            0,
        ).astype(np.int32)
        if self.demands.sum() == 0:
            k0 = int(self.rng.integers(0, self.num_users))
            self.demands[k0] = 1
            self.rem_slots[k0] = T_SERVICE_MIN

        self.t = 0
        self.E = E_MAX_JOULES
        self.energy_used = 0.0
        self.total_bits = 0.0
        self.last_channel = compute_a2g_channel(
            self.uav_pos, self.user_xy, rng=self.rng, shadow_std_db=self.shadow_std_db
        )

    def _step_users_and_demands(self):
        """Update mobile user positions via Maxwell-Boltzmann + boundary reflection, and Poisson demands."""
        # Correlated Maxwell-Boltzmann velocity update (preserves exact N(0, v_rms^2) marginal distribution!)
        alpha = 0.75
        noise = self.rng.normal(0.0, self.v_rms, size=(self.num_users, 2))
        self.user_vel = alpha * self.user_vel + math.sqrt(1.0 - alpha * alpha) * noise
        next_xy = self.user_xy + self.user_vel * self.dt

        # Boundary reflection mechanism on [40, AREA_SIZE_M - 40] (Section 1 & 2.1)
        low_b, high_b = 40.0, AREA_SIZE_M - 40.0
        for axis in (0, 1):
            under = next_xy[:, axis] < low_b
            if np.any(under):
                next_xy[under, axis] = 2.0 * low_b - next_xy[under, axis]
                self.user_vel[under, axis] *= -1.0
            over = next_xy[:, axis] > high_b
            if np.any(over):
                next_xy[over, axis] = 2.0 * high_b - next_xy[over, axis]
                self.user_vel[over, axis] *= -1.0
        self.user_xy = np.clip(next_xy, low_b, high_b)

        # Discrete-time Poisson service arrivals & Uniform duration U{T_min, T_max} (Section 2.1, Fig. 2)
        active_mask = self.demands == 1
        idle_mask = ~active_mask

        self.rem_slots[active_mask] -= 1
        finished = active_mask & (self.rem_slots <= 0)
        self.demands[finished] = 0
        self.rem_slots[finished] = 0

        arrivals = idle_mask & (self.rng.random(self.num_users) < self.demand_prob)
        if np.any(arrivals):
            self.demands[arrivals] = 1
            self.rem_slots[arrivals] = self.rng.integers(
                T_SERVICE_MIN, T_SERVICE_MAX + 1, size=int(arrivals.sum())
            )
        if self.demands.sum() == 0:
            k0 = int(self.rng.integers(0, self.num_users))
            self.demands[k0] = 1
            self.rem_slots[k0] = T_SERVICE_MIN

    def step_physics_and_ofdma(
        self,
        v_norm: np.ndarray,
        assoc_decision: np.ndarray,
        bw_weights: np.ndarray,
        fixed_subbands: bool = False,
    ) -> Tuple[float, bool, bool, dict]:
        """
        Execute 1 slot:
          1. Move UAV by first-order 3D kinematics (Eq. 4) within C7, C8, C9
          2. Evaluate A2G channel SNR & coverage C2, C5
          3. Apply user association C3, C4 and OFDMA bandwidth C6
          4. Compute reward Eq. (18)-(21), energy consumption, and advance users/demands.
        """
        v_norm = np.clip(np.asarray(v_norm, dtype=np.float64), -1.0, 1.0)
        self.uav_vel = v_norm * V_MAX_MPS
        self.uav_pos[0] = float(np.clip(self.uav_pos[0] + self.uav_vel[0] * self.dt, 0.0, AREA_SIZE_M))
        self.uav_pos[1] = float(np.clip(self.uav_pos[1] + self.uav_vel[1] * self.dt, 0.0, AREA_SIZE_M))
        self.uav_pos[2] = float(np.clip(self.uav_pos[2] + self.uav_vel[2] * self.dt * 0.35, H_MIN_M, H_MAX_M))

        ch = compute_a2g_channel(
            self.uav_pos, self.user_xy, rng=self.rng, shadow_std_db=self.shadow_std_db
        )
        self.last_channel = ch

        dem = self.demands.astype(bool)
        cov = ch["covered"] > 0.5
        feasible = dem & cov  # N(t) = {j : rho_j(t)=1, I_j(t)=1}

        assoc_bool = (np.asarray(assoc_decision) > 0.5) & feasible  # M(t)

        bw_alloc = np.zeros(self.num_users, dtype=np.float64)
        if fixed_subbands:
            # Static Fixed-Position (FP) benchmark: static equal subband 1/J without dynamic reallocation
            bw_alloc[assoc_bool] = 1.0 / float(self.num_users)
        elif np.any(assoc_bool):
            w = np.maximum(1e-6, np.asarray(bw_weights, dtype=np.float64)[assoc_bool])
            bw_alloc[assoc_bool] = w / float(np.sum(w))

        rates_mbps = bw_alloc * BANDWIDTH_MHZ * ch["spec_eff"]
        sum_rate_mbps = float(np.sum(rates_mbps))

        demanding_count = int(np.sum(dem))
        covered_count = int(np.sum(feasible))
        served_count = int(np.sum(assoc_bool))

        # KPIs & Reward Components (Eqs. 18-21)
        r_dtr = float(np.clip(sum_rate_mbps / (BANDWIDTH_MHZ * SPEC_EFF_REF), 0.0, 1.25))
        r_ser = float(served_count / demanding_count) if demanding_count > 0 else 1.0
        avg_dem_dist = float(np.mean(ch["horiz_dist_m"][dem])) if demanding_count > 0 else 0.0
        r_dis = float(np.clip((avg_dem_dist - D_MAX_PENALTY_M) / D_MAX_PENALTY_M, -1.0, 0.5))

        reward = K1_DTR * r_dtr + K2_SER * r_ser - K3_DIS * r_dis

        # Zeng et al. (2019) rotary-wing propulsion power & energy telemetry
        horiz_speed = float(np.hypot(self.uav_vel[0], self.uav_vel[1]))
        power_w = float(propulsion_power(horiz_speed))
        self.energy_used += power_w * self.dt
        self.E = max(0.0, self.E - power_w * self.dt)
        self.total_bits += sum_rate_mbps * 1.0e6 * self.dt

        self.t += 1
        truncated = self.t >= self.T
        terminated = False

        info = {
            "uav_pos": self.uav_pos.copy(),
            "uav_vel": self.uav_vel.copy(),
            "sum_rate_mbps": sum_rate_mbps,
            "r_dtr": r_dtr,
            "service_ratio": r_ser,
            "avg_service_dist_m": avg_dem_dist,
            "demanding_count": demanding_count,
            "covered_count": covered_count,
            "served_count": served_count,
            "power_w": power_w,
            "battery_pct": max(0.0, 100.0 * self.E / E_MAX_JOULES),
            "energy_j": self.energy_used,
            "ee_mbit_per_j": (self.total_bits / 1.0e6) / max(self.energy_used, 1e-6),
            "bw_alloc": bw_alloc,
            "served_mask": assoc_bool.astype(np.int32),
            "reward": float(reward),
        }

        if not truncated:
            self._step_users_and_demands()
            self.last_channel = compute_a2g_channel(
                self.uav_pos, self.user_xy, rng=self.rng, shadow_std_db=self.shadow_std_db
            )

        return float(reward), terminated, truncated, info


def select_user_slots(
    uav_pos: np.ndarray,
    user_xy: np.ndarray,
    demands: np.ndarray,
    slot_count: int = MODEL_USER_SLOTS,
) -> np.ndarray:
    """
    Map arbitrary user count J (e.g., 20, 30, 40, 60, 80) into fixed `slot_count=30` neural slots:
      - If J == 30: identity order [0..29]
      - If J > 30 : prioritize active demanding users & closest horizontal proximity to UAV
      - If J < 30 : identity order [0..J-1] (caller zero-pads remaining slots).
    """
    n = len(demands)
    if n <= slot_count:
        return np.arange(n, dtype=np.int64)
    dists = np.hypot(user_xy[:, 0] - uav_pos[0], user_xy[:, 1] - uav_pos[1])
    # Sort key: demanding users first (-demands), then smaller distance
    order = np.lexsort((dists, -demands))
    return np.sort(order[:slot_count])


def build_baseline_obs(
    uav_pos: np.ndarray,
    user_xy: np.ndarray,
    demands: np.ndarray,
    slot_count: int = MODEL_USER_SLOTS,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Construct the (3 + 3*slot_count = 93)-dim raw state S(t) of Eq. (17) in Chu et al. (2026):
      S(t) = {p_uav(t), p_1(t)..p_J(t), rho_1(t)..rho_J(t)} scaled to [-1, 1].
    """
    idx = select_user_slots(uav_pos, user_xy, demands, slot_count)
    ux = (uav_pos[0] / AREA_SIZE_M) * 2.0 - 1.0
    uy = (uav_pos[1] / AREA_SIZE_M) * 2.0 - 1.0
    uh = ((uav_pos[2] - H_MIN_M) / (H_MAX_M - H_MIN_M)) * 2.0 - 1.0

    pos_slots = np.full((slot_count, 2), -1.0, dtype=np.float32)
    dem_slots = np.zeros(slot_count, dtype=np.float32)
    k = len(idx)
    pos_slots[:k, 0] = (user_xy[idx, 0] / AREA_SIZE_M) * 2.0 - 1.0
    pos_slots[:k, 1] = (user_xy[idx, 1] / AREA_SIZE_M) * 2.0 - 1.0
    dem_slots[:k] = demands[idx].astype(np.float32)

    obs = np.concatenate(
        [np.array([ux, uy, uh], dtype=np.float32), pos_slots.ravel(), dem_slots]
    ).astype(np.float32)
    return obs, idx


def build_aspor_obs(
    uav_pos: np.ndarray,
    user_xy: np.ndarray,
    demands: np.ndarray,
    snr_db: np.ndarray,
    slot_count: int = MODEL_USER_SLOTS,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Construct the (7 + 6*slot_count = 187)-dim Channel & Geometry-Aware observation for ASPOR:
      - Global UAV & Demand Context (7 dims):
          [uav_x_norm, uav_y_norm, uav_h_norm, d_centroid_x, d_centroid_y, dem_ratio, cov_dem_ratio]
      - 30 Per-User Tokens (30 x 6 = 180 dims):
          [rel_dx, rel_dy, horiz_dist_norm, demand_rho, covered_I, spec_eff_norm]
    """
    idx = select_user_slots(uav_pos, user_xy, demands, slot_count)
    ux = (uav_pos[0] / AREA_SIZE_M) * 2.0 - 1.0
    uy = (uav_pos[1] / AREA_SIZE_M) * 2.0 - 1.0
    uh = ((uav_pos[2] - H_MIN_M) / (H_MAX_M - H_MIN_M)) * 2.0 - 1.0

    dem_mask = demands > 0.5
    cov_mask = snr_db >= SNR_THRESHOLD_DB
    if np.any(dem_mask):
        cx = float(np.mean(user_xy[dem_mask, 0]) - uav_pos[0]) / (0.5 * AREA_SIZE_M)
        cy = float(np.mean(user_xy[dem_mask, 1]) - uav_pos[1]) / (0.5 * AREA_SIZE_M)
        dem_ratio = float(np.mean(dem_mask))
        cov_dem_ratio = float(np.sum(dem_mask & cov_mask) / np.sum(dem_mask))
    else:
        cx, cy, dem_ratio, cov_dem_ratio = 0.0, 0.0, 0.0, 1.0

    tokens = np.zeros((slot_count, 6), dtype=np.float32)
    k = len(idx)
    if k > 0:
        dx = (user_xy[idx, 0] - uav_pos[0]) / (0.5 * AREA_SIZE_M)
        dy = (user_xy[idx, 1] - uav_pos[1]) / (0.5 * AREA_SIZE_M)
        hd = np.hypot(user_xy[idx, 0] - uav_pos[0], user_xy[idx, 1] - uav_pos[1]) / AREA_SIZE_M
        rho = demands[idx].astype(np.float32)
        cov = (snr_db[idx] >= SNR_THRESHOLD_DB).astype(np.float32)
        snr_lin = np.power(10.0, np.clip(snr_db[idx], -20.0, 60.0) / 10.0)
        spec_norm = np.log2(1.0 + snr_lin) / SPEC_EFF_REF

        tokens[:k, 0] = dx
        tokens[:k, 1] = dy
        tokens[:k, 2] = hd
        tokens[:k, 3] = rho
        tokens[:k, 4] = cov
        tokens[:k, 5] = spec_norm

    global_vec = np.array([ux, uy, uh, cx, cy, dem_ratio, cov_dem_ratio], dtype=np.float32)
    obs = np.concatenate([global_vec, tokens.ravel()]).astype(np.float32)
    return obs, idx


def decode_baseline_action(
    raw_action: np.ndarray,
    active_idx: np.ndarray,
    num_users: int,
    slot_count: int = MODEL_USER_SLOTS,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Decode (3 + 2*slot_count = 63)-dim latent action of SPOR / PPO / DDPG (Eq. 26):
      - action[0:3]   -> 3D normalized velocity
      - action[3:33]  -> threshold binarization (> 0.0) for user association varpi_j(t)
      - action[33:63] -> positive bandwidth weight b_j(t)
    """
    act = np.clip(np.asarray(raw_action, dtype=np.float64), -1.0, 1.0)
    v_norm = act[0:3]
    assoc_lat = act[3 : 3 + slot_count]
    bw_lat = act[3 + slot_count : 3 + 2 * slot_count]

    assoc = np.zeros(num_users, dtype=np.int32)
    bw = np.zeros(num_users, dtype=np.float64)
    k = len(active_idx)
    if k > 0:
        assoc[active_idx] = (assoc_lat[:k] > -0.05).astype(np.int32)
        # Smooth positive mapping from [-1, 1] -> [0.05, 2.05]
        bw[active_idx] = (bw_lat[:k] + 1.05)
    return v_norm, assoc, bw


def decode_aspor_action(
    raw_action: np.ndarray,
    active_idx: np.ndarray,
    num_users: int,
    demands: np.ndarray,
    snr_db: np.ndarray,
    slot_count: int = MODEL_USER_SLOTS,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Decode (3 + slot_count = 33)-dim action of ASPOR:
      - action[0:3]  -> 3D normalized UAV velocity
      - Feasibility-guaranteed association: connects ALL covered demanding users in active slots
        (eliminating random threshold dropouts while strictly satisfying C3, C4, C5 of Eq. 16)
      - action[3:33] -> Channel-Guided Masked Softmax OFDMA bandwidth allocation:
        combines learned neural priority logits with Shannon spectral-efficiency gain.
    """
    act = np.clip(np.asarray(raw_action, dtype=np.float64), -1.0, 1.0)
    v_norm = act[0:3]
    bw_logits = act[3 : 3 + slot_count]

    feasible = (demands > 0.5) & (snr_db >= SNR_THRESHOLD_DB)
    assoc = feasible.astype(np.int32)
    bw = np.zeros(num_users, dtype=np.float64)

    if np.any(feasible):
        neural_adj = np.zeros(num_users, dtype=np.float64)
        k = len(active_idx)
        if k > 0:
            neural_adj[active_idx] = 2.2 * bw_logits[:k]
        snr_lin = np.power(10.0, np.clip(snr_db[feasible], -10.0, 60.0) / 10.0)
        spec = np.log2(1.0 + snr_lin)
        logits = neural_adj[feasible] + 1.5 * np.log(spec + 1e-3)
        logits = logits - np.max(logits)
        exp_w = np.exp(logits)
        soft_w = exp_w / np.sum(exp_w)
        m_cnt = len(soft_w)
        bw[feasible] = 0.98 * soft_w + (0.02 / m_cnt)

    return v_norm, assoc, bw


class BaselineEmergencyEnv(gym.Env):
    """Gymnasium environment for SPOR (Baseline Paper), Standard PPO, and DDPG."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        num_users: int = DEFAULT_NUM_USERS,
        demand_prob: float = DEFAULT_DEMAND_PROB,
        shadow_std_db: float = SHADOW_STD_DB,
        randomize_start: bool = False,
    ):
        super().__init__()
        self.core = EmergencyWirelessCore(
            num_users=num_users,
            demand_prob=demand_prob,
            shadow_std_db=shadow_std_db,
            randomize_start=randomize_start,
        )
        obs_dim = 3 + 3 * MODEL_USER_SLOTS   # 93
        act_dim = 3 + 2 * MODEL_USER_SLOTS   # 63
        self.observation_space = spaces.Box(-2.0, 2.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(act_dim,), dtype=np.float32)
        self._active_idx = np.arange(min(num_users, MODEL_USER_SLOTS), dtype=np.int64)

    def reset(self, seed: Optional[int] = None, options: Optional[dict] = None):
        super().reset(seed=seed)
        self.core.reset(seed=seed, options=options)
        obs, self._active_idx = build_baseline_obs(
            self.core.uav_pos, self.core.user_xy, self.core.demands
        )
        return obs, {}

    def step(self, action):
        v_norm, assoc, bw = decode_baseline_action(
            action, self._active_idx, self.core.num_users
        )
        reward, terminated, truncated, info = self.core.step_physics_and_ofdma(v_norm, assoc, bw)
        obs, self._active_idx = build_baseline_obs(
            self.core.uav_pos, self.core.user_xy, self.core.demands
        )
        return obs, reward, terminated, truncated, info


class ASPOREmergencyEnv(gym.Env):
    """Gymnasium environment for Proposed ASPOR (Attention & Channel-Aware SFE-PPO)."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        num_users: int = DEFAULT_NUM_USERS,
        demand_prob: float = DEFAULT_DEMAND_PROB,
        shadow_std_db: float = SHADOW_STD_DB,
        randomize_start: bool = False,
    ):
        super().__init__()
        self.core = EmergencyWirelessCore(
            num_users=num_users,
            demand_prob=demand_prob,
            shadow_std_db=shadow_std_db,
            randomize_start=randomize_start,
        )
        obs_dim = 7 + 6 * MODEL_USER_SLOTS   # 187
        act_dim = 3 + MODEL_USER_SLOTS       # 33
        self.observation_space = spaces.Box(-5.0, 5.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(act_dim,), dtype=np.float32)
        self._active_idx = np.arange(min(num_users, MODEL_USER_SLOTS), dtype=np.int64)

    def reset(self, seed: Optional[int] = None, options: Optional[dict] = None):
        super().reset(seed=seed)
        self.core.reset(seed=seed, options=options)
        obs, self._active_idx = build_aspor_obs(
            self.core.uav_pos,
            self.core.user_xy,
            self.core.demands,
            self.core.last_channel["snr_db"],
        )
        return obs, {}

    def step(self, action):
        # Decode velocity first, then after UAV moves in step_physics_and_ofdma we evaluate channel;
        # use pre-step SNR + updated geometry for crisp bandwidth allocation.
        act = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        v_norm = act[0:3]
        next_pos = np.array(
            [
                np.clip(self.core.uav_pos[0] + v_norm[0] * V_MAX_MPS * self.core.dt, 0.0, AREA_SIZE_M),
                np.clip(self.core.uav_pos[1] + v_norm[1] * V_MAX_MPS * self.core.dt, 0.0, AREA_SIZE_M),
                np.clip(self.core.uav_pos[2] + v_norm[2] * V_MAX_MPS * self.core.dt * 0.35, H_MIN_M, H_MAX_M),
            ],
            dtype=np.float64,
        )
        est_ch = compute_a2g_channel(next_pos, self.core.user_xy, rng=None, shadow_std_db=0.0)
        _, assoc, bw = decode_aspor_action(
            act, self._active_idx, self.core.num_users, self.core.demands, est_ch["snr_db"]
        )
        reward, terminated, truncated, info = self.core.step_physics_and_ofdma(v_norm, assoc, bw)
        obs, self._active_idx = build_aspor_obs(
            self.core.uav_pos,
            self.core.user_xy,
            self.core.demands,
            self.core.last_channel["snr_db"],
        )
        return obs, reward, terminated, truncated, info
