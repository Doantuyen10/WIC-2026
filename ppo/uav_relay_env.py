"""
UAV-Assisted 5G NR Emergency Communication Network Environment (Gymnasium + NS-3 Twin).

Implements the 3D UAV-BS 5G NR A2G OFDMA emergency communication model:
  - 3D Operational Area : 5000 m x 5000 m x 200 m, UAV altitude h in [50, 100] m, v_max = 25 m/s
  - Gazebo 3D Mapping   : 200 m x 200 m ([-100, 100]^2 m, scale 1:25; gz_z = h / 5 in [10, 20] m)
  - User Mobility       : Multi-commune flooded village clusters + Maxwell-Boltzmann motion + reflection
  - Service Demand      : Discrete-time Poisson arrival (prob P_i) + Uniform duration U{T_min, T_max}
  - 5G NR A2G Channel   : 3GPP TR 36.777 UMa-AV (UAV) / TR 38.901 UMa (Veh), 3.5 GHz n78, 16e/4p MIMO
  - 5G NR OFDMA Alloc   : Bandwidth B = 20 MHz, Pt = 4.0 W + 9.03 dB BF gain, noise = -96 dBm, SNR >= 5 dB
  - Multi-Objective Rew : r_t = k1 * r_dtr + k2 * r_ser - k3 * r_dis

Provides `BaselineEmergencyEnv` (raw (3 + 3*J)-dim state & (3 + 2*J)-dim hybrid action)
shared by SPOR (primary), PPO, and DDPG on top of `EmergencyWirelessCore`.
"""

import math
from typing import Dict, Optional, Tuple

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from ppo.uav_bs_env import propulsion_power

CONTRACT = "uav_emergency_5g_sb3_v2"

# Wireless Domain Constants (5 km x 5 km regional flood disaster, scale 1:25)
AREA_SIZE_M = 5000.0
SCALE_XY = 25.0
H_MIN_M = 50.0
H_MAX_M = 100.0
V_MAX_MPS = 25.0
SLOT_DT_S = 2.0
EPISODE_STEPS = 100          # 100 slots * 2.0s = 200s mission per episode
POLICY_DT = 0.5              # ROS 2 closed-loop control update period (2 Hz)

DEFAULT_NUM_USERS = 30
MODEL_USER_SLOTS = 80
USER_V_RMS_MPS = 4.0         # Maxwell-Boltzmann RMS speed per axis (regional movement)
DEFAULT_DEMAND_PROB = 0.5    # P_i = 0.5
T_SERVICE_MIN = 2
T_SERVICE_MAX = 6

# 5G NR Sub-6 GHz (3GPP TR 36.777 UMa-AV / TR 38.901 UMa, 3.5 GHz n78, 20 MHz, 16e/4p MIMO)
FREQ_GHZ = 3.5
TX_POWER_W = 4.0
TX_POWER_DBM = 10.0 * math.log10(TX_POWER_W / 1e-3)   # 36.0206 dBm
BF_ARRAY_GAIN_DB = 9.03089987                         # 10*log10(4) + 10*log10(2) for 2x4x2 gNB x 1x2x2 UE
ANTENNA_GAIN_DB = 5.0
EIRP_DBM = TX_POWER_DBM + ANTENNA_GAIN_DB
BANDWIDTH_HZ = 20.0e6
BANDWIDTH_MHZ = 20.0
NOISE_DBM = -96.0                                     # -174 + 10*log10(20e6) + 5 dB NF
SNR_THRESHOLD_DB = 5.0                                # 3GPP TS 38.214 QPSK/CQI>=4 decoding threshold
ENV_ETA = 12.08
ENV_VARSIGMA = 0.11
ALPHA_LOS_DB = 38.88                                  # 28.0 + 20*log10(3.5)
ALPHA_NLOS_DB = 24.42                                 # 13.54 + 20*log10(3.5)
BETA_LOS = 22.0
BETA_NLOS = 39.08
URBAN_CLUTTER_LOSS_DB = 4.0                           # Urban foliage & building clutter loss on NLoS
SHADOW_STD_LOS_DB = 4.0
SHADOW_STD_NLOS_DB = 6.0
SHADOW_STD_DB = 6.0
SNR_MAX_REF_DB = 27.0
SPEC_EFF_REF = math.log2(1.0 + 10.0 ** (SNR_MAX_REF_DB / 10.0))  # ~8.972 bps/Hz
D_MAX_PENALTY_M = 3600.0

# Reward weights (k1 + k2 + k3 = 1.0, Eq. 18)
K1_DTR = 0.40
K2_SER = 0.40
K3_DIS = 0.20

# Initial UAV takeoff / Fixed-Position (FP) benchmark coordinates:
# Emergency Command Helipad at Gazebo (-65, -65, 15m) <-> Wireless (875, 875, 75m) at 1:25
INITIAL_UAV_POS = np.array([875.0, 875.0, 75.0], dtype=np.float64)
E_MAX_JOULES = 40000.0


def wireless_to_gazebo(wx: float, wy: float, wh: float) -> Tuple[float, float, float]:
    """Map [0, 5000]x[0, 5000]x[50, 100] wireless coords to Gazebo [-100, 100]x[-100, 100]x[10, 20] m."""
    gx = (float(wx) / SCALE_XY) - 100.0
    gy = (float(wy) / SCALE_XY) - 100.0
    gz = max(0.34, float(wh) / 5.0)
    return gx, gy, gz


def gazebo_to_wireless(gx: float, gy: float, gz: float) -> Tuple[float, float, float]:
    """Map Gazebo 3D pose back to [0, 5000]x[0, 5000]x[0, 200] m wireless domain."""
    wx = float(np.clip((gx + 100.0) * SCALE_XY, 0.0, AREA_SIZE_M))
    wy = float(np.clip((gy + 100.0) * SCALE_XY, 0.0, AREA_SIZE_M))
    wh = float(np.clip(gz * 5.0, 5.0, 200.0))
    return wx, wy, wh


def compute_a2g_channel(
    uav_pos: np.ndarray,
    user_xy: np.ndarray,
    rng: Optional[np.random.Generator] = None,
    shadow_std_db: float = SHADOW_STD_DB,
) -> Dict[str, np.ndarray]:
    """
    Exact Python twin of ComputeUmaBgSnrDb in ns3_sim/uav_iot_5glena_server.cc:
    3GPP TR 36.777 Table B-1 (UMa-AV, h > 30m) vs TR 38.901 Table 7.4.2-1 (UMa, h <= 30m),
    with exact 3GPP breakpoint pathloss and 16e/4p Massive MIMO beamforming gain.
    """
    uav_pos = np.asarray(uav_pos, dtype=np.float64)
    user_xy = np.asarray(user_xy, dtype=np.float64)
    dx = user_xy[:, 0] - uav_pos[0]
    dy = user_xy[:, 1] - uav_pos[1]
    horiz_d = np.hypot(dx, dy)
    gh = float(uav_pos[2])
    h_ut = 1.5
    dh = max(1.0, gh - h_ut)
    d3d = np.maximum(1.0, np.sqrt(horiz_d * horiz_d + dh * dh))

    if gh > 30.0:
        h_eff = float(np.clip(gh, 22.5, 100.0))
        d1 = max(460.0 * math.log10(h_eff) - 700.0, 18.0)
        p1 = max(100.0, 4300.0 * math.log10(h_eff) - 3800.0)
        p_los = np.where(
            horiz_d <= d1,
            1.0,
            d1 / np.maximum(horiz_d, 1e-6)
            + np.exp(-horiz_d / p1) * (1.0 - d1 / np.maximum(horiz_d, 1e-6)),
        )
        p_los = np.clip(p_los, 0.0, 1.0)
    else:
        p_los = np.where(
            horiz_d <= 18.0,
            1.0,
            18.0 / np.maximum(horiz_d, 1e-6)
            + np.exp(-horiz_d / 63.0) * (1.0 - 18.0 / np.maximum(horiz_d, 1e-6)),
        )
        p_los = np.clip(p_los, 0.0, 1.0)
    p_nlos = 1.0 - p_los

    h_bs_p = max(1.0, gh - 1.0)
    h_ut_p = max(0.5, h_ut - 1.0)
    d_bp = 4.0 * h_bs_p * h_ut_p * (FREQ_GHZ * 1.0e9) / 3.0e8
    log_d = np.log10(d3d)
    l_los_mean = np.where(
        horiz_d <= d_bp,
        ALPHA_LOS_DB + BETA_LOS * log_d,
        ALPHA_LOS_DB + 40.0 * log_d - 9.0 * math.log10(d_bp * d_bp + dh * dh),
    )
    l_nlos_mean = np.maximum(l_los_mean, ALPHA_NLOS_DB + BETA_NLOS * log_d + URBAN_CLUTTER_LOSS_DB)
    if rng is not None and shadow_std_db > 0.0:
        g_los = rng.normal(0.0, SHADOW_STD_LOS_DB, size=len(d3d))
        g_nlos = rng.normal(0.0, SHADOW_STD_NLOS_DB, size=len(d3d))
    else:
        g_los = np.zeros(len(d3d), dtype=np.float64)
        g_nlos = np.zeros(len(d3d), dtype=np.float64)

    l_avg = p_los * (l_los_mean + g_los) + p_nlos * (l_nlos_mean + g_nlos)
    eff_bf_gain = p_los * BF_ARRAY_GAIN_DB + p_nlos * (BF_ARRAY_GAIN_DB * 0.55)
    rx_dbm = (TX_POWER_DBM + eff_bf_gain) - l_avg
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
            self.uav_pos[0] = float(np.clip(self.uav_pos[0] + self.rng.uniform(-400.0, 900.0), 250.0, AREA_SIZE_M - 250.0))
            self.uav_pos[1] = float(np.clip(self.uav_pos[1] + self.rng.uniform(-400.0, 900.0), 250.0, AREA_SIZE_M - 250.0))
            self.uav_pos[2] = float(self.rng.uniform(H_MIN_M, H_MAX_M))
        if options and "uav_pos" in options:
            self.uav_pos = np.asarray(options["uav_pos"], dtype=np.float64).copy()

        self.uav_vel = np.zeros(3, dtype=np.float64)

        # Multi-commune flooded village clusters inside 5 km x 5 km district (80% clustered, 20% scattered)
        low_b, high_b = 225.0, AREA_SIZE_M - 225.0
        n_clusters = int(self.rng.integers(1, 3))
        centers = self.rng.uniform(750.0, AREA_SIZE_M - 750.0, size=(n_clusters, 2))
        n_clustered = int(round(0.8 * self.num_users))
        n_scatter = self.num_users - n_clustered
        parts = []
        if n_clustered > 0:
            c_idx = self.rng.integers(0, n_clusters, size=n_clustered)
            parts.append(centers[c_idx] + self.rng.normal(0.0, 520.0, size=(n_clustered, 2)))
        if n_scatter > 0:
            parts.append(self.rng.uniform(low_b, high_b, size=(n_scatter, 2)))
        self.user_xy = np.clip(np.vstack(parts), low_b, high_b)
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

        # Boundary reflection mechanism on [225, AREA_SIZE_M - 225]
        low_b, high_b = 225.0, AREA_SIZE_M - 225.0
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


class BaselineEmergencyEnv(gym.Env):
    """Gymnasium environment for SPOR (Baseline Paper), Standard PPO, and DDPG."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        num_users: int = DEFAULT_NUM_USERS,
        demand_prob: float = DEFAULT_DEMAND_PROB,
        shadow_std_db: float = SHADOW_STD_DB,
        randomize_start: bool = False,
        randomize_users: bool = False,
    ):
        super().__init__()
        self.randomize_users = bool(randomize_users)
        self.core = EmergencyWirelessCore(
            num_users=num_users,
            demand_prob=demand_prob,
            shadow_std_db=shadow_std_db,
            randomize_start=randomize_start,
        )
        obs_dim = 3 + 3 * MODEL_USER_SLOTS   # 243
        act_dim = 3 + 2 * MODEL_USER_SLOTS   # 163
        self.observation_space = spaces.Box(-2.0, 2.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(act_dim,), dtype=np.float32)
        self._active_idx = np.arange(min(num_users, MODEL_USER_SLOTS), dtype=np.int64)

    def reset(self, seed: Optional[int] = None, options: Optional[dict] = None):
        super().reset(seed=seed)
        if self.randomize_users and (options is None or "num_users" not in options):
            j_choice = int(self.np_random.choice([20, 30, 40, 60, 80]))
            opts = dict(options or {})
            opts["num_users"] = j_choice
            self.core.reset(seed=seed, options=opts)
        else:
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
