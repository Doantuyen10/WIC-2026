"""
Closed-Loop SB3 Inference & Resource Allocation Bridge for ROS 2 + Gazebo + NS-3.

Supports live runtime switching between all 5 methods on the Web Dashboard:
  - `aspor` : Proposed Attention & Channel-Aware SFE-PPO + Feasibility-Guided OFDMA
  - `spor`  : Baseline Paper (Chu et al., Drones 2026, 10, 233) 256x256 SFE-PPO
  - `ppo`   : Standard SB3 PPO without SFE
  - `ddpg`  : Standard SB3 Off-Policy DDPG
  - `fp`    : Fixed-Position Strategy at Emergency Helipad (350, 350, 75m)
"""

import hashlib
import json
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np
from stable_baselines3 import DDPG, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from ppo.uav_bs_env import propulsion_power
from ppo.uav_relay_env import (
    AREA_SIZE_M,
    ASPOREmergencyEnv,
    BaselineEmergencyEnv,
    CONTRACT,
    E_MAX_JOULES,
    H_MAX_M,
    H_MIN_M,
    INITIAL_UAV_POS,
    POLICY_DT,
    V_MAX_MPS,
    build_aspor_obs,
    build_baseline_obs,
    compute_a2g_channel,
    decode_aspor_action,
    decode_baseline_action,
    gazebo_to_wireless,
    wireless_to_gazebo,
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class PPOFleetBridge:
    """Manages closed-loop SB3 trajectory & OFDMA bandwidth allocation for `uav_1`."""

    SUPPORTED_ALGOS = ("aspor", "spor", "ppo", "ddpg", "fp")

    def __init__(self, ppo_dir: Path, verify_hashes: bool = True):
        self.ppo_dir = Path(ppo_dir)
        self.models_dir = self.ppo_dir / "models"
        meta_path = self.models_dir / "ppo_model_meta.json"
        if not meta_path.is_file():
            raise FileNotFoundError(f"Missing PPO metadata contract: {meta_path}")

        self.meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if self.meta.get("contract") != CONTRACT:
            raise ValueError(
                f"Contract mismatch: expected {CONTRACT}, got {self.meta.get('contract')}"
            )

        self.hashes_verified = False
        if verify_hashes:
            file_checks = {
                "env_sha256": self.ppo_dir / "uav_relay_env.py",
                "spor_models_sha256": self.ppo_dir / "spor_models.py",
                "base_env_sha256": self.ppo_dir / "uav_bs_env.py",
            }
            for key, fp in file_checks.items():
                expected = self.meta.get(key)
                if expected and _sha256(fp) != expected:
                    raise ValueError(f"SHA-256 mismatch for {fp.name}")

            for algo, art in self.meta.get("artifacts", {}).items():
                mp = self.models_dir / art["model_file"]
                vp = self.models_dir / art["vecnorm_file"]
                if _sha256(mp) != art["model_sha256"]:
                    raise ValueError(f"SHA-256 mismatch for {mp.name}")
                if _sha256(vp) != art["vecnorm_sha256"]:
                    raise ValueError(f"SHA-256 mismatch for {vp.name}")
            self.hashes_verified = True

        self.models: Dict[str, Tuple[object, VecNormalize]] = {}
        for algo in ("aspor", "spor", "ppo", "ddpg"):
            art = self.meta["artifacts"][algo]
            mp = self.models_dir / art["model_file"]
            vp = self.models_dir / art["vecnorm_file"]
            env_cls = ASPOREmergencyEnv if algo == "aspor" else BaselineEmergencyEnv
            vn = VecNormalize.load(str(vp), DummyVecEnv([lambda cls=env_cls: cls()]))
            vn.training = False
            vn.norm_reward = False
            loader = DDPG if algo == "ddpg" else PPO
            model = loader.load(str(mp), env=vn, device="cpu")
            self.models[algo] = (model, vn)

        self.active_algo = "aspor"
        self.energy_j = E_MAX_JOULES
        self.energy_used_j = 0.0
        self.total_bits = 0.0
        self.step_count = 0
        self.telemetry = self._init_telemetry()

    def _init_telemetry(self) -> dict:
        gx, gy, gz = wireless_to_gazebo(*INITIAL_UAV_POS)
        return {
            "uav_1": {
                "x": round(gx, 2),
                "y": round(gy, 2),
                "z": round(gz, 2),
                "wx": round(float(INITIAL_UAV_POS[0]), 1),
                "wy": round(float(INITIAL_UAV_POS[1]), 1),
                "wh": round(float(INITIAL_UAV_POS[2]), 1),
                "target_x": round(gx, 2),
                "target_y": round(gy, 2),
                "target_z": round(gz, 2),
                "vx_cmd": 0.0,
                "vy_cmd": 0.0,
                "vz_cmd": 0.0,
                "speed_mps": 0.0,
                "power_w": 0.0,
                "battery_pct": 100.0,
                "energy_kj": 0.0,
                "ee_kbit_per_j": 0.0,
                "ns3_feedback_active": False,
                "algo": "aspor",
                "step": 0,
            }
        }

    def set_algorithm(self, algo_name: str):
        algo = str(algo_name).lower().strip()
        if algo == "ppo_std":
            algo = "ppo"
        if algo in self.SUPPORTED_ALGOS:
            self.active_algo = algo

    def _extract_users_from_state(
        self, uav_wpos: np.ndarray, iot_telemetry: Optional[dict], ns3_state: Optional[dict]
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, bool, float]:
        """Extract 30 mobile user positions, Poisson demands, and live NS-3 SNRs."""
        if ns3_state and ns3_state.get("users"):
            users = ns3_state["users"]
            xy = np.array([[float(u["x"]), float(u["y"])] for u in users], dtype=np.float64)
            dem = np.array([int(u.get("demand", 1)) for u in users], dtype=np.int32)
            snr = np.array([float(u.get("snr_db", 0.0)) for u in users], dtype=np.float64)
            rate_mbps = float(ns3_state.get("summary", {}).get("total_rate_mbps", 0.0))
            return xy, dem, snr, True, rate_mbps

        if iot_telemetry and iot_telemetry.get("users"):
            users = iot_telemetry["users"]
            xy = np.array([[float(u["x"]), float(u["y"])] for u in users], dtype=np.float64)
            dem = np.array([int(u.get("demand", 1)) for u in users], dtype=np.int32)
            ch = compute_a2g_channel(uav_wpos, xy, rng=None, shadow_std_db=0.0)
            return xy, dem, ch["snr_db"], False, 0.0

        # Fallback uniform grid
        xy = np.column_stack(
            [
                np.linspace(200.0, 1800.0, 30),
                np.linspace(1800.0, 200.0, 30),
            ]
        )
        dem = np.ones(30, dtype=np.int32)
        ch = compute_a2g_channel(uav_wpos, xy, rng=None, shadow_std_db=0.0)
        return xy, dem, ch["snr_db"], False, 0.0

    def update_energy_only(
        self,
        uav_poses: Dict[str, dict],
        ns3_state: Optional[dict],
        dt: float = POLICY_DT,
    ) -> dict:
        p = uav_poses.get("uav_1", {})
        gx = float(p.get("x", -65.0))
        gy = float(p.get("y", -65.0))
        gz = float(p.get("z", 0.34))
        wx, wy, wh = gazebo_to_wireless(gx, gy, gz)

        motors_on = bool(p.get("motors_enabled", False)) and gz > 0.6
        # Wireless equivalent horizontal speed (scale 10x from Gazebo physical velocity)
        gz_speed = float(np.hypot(float(p.get("vx", 0.0)), float(p.get("vy", 0.0))))
        w_speed = min(V_MAX_MPS, gz_speed * 3.0)

        rate_mbps = float((ns3_state or {}).get("summary", {}).get("total_rate_mbps", 0.0))
        if motors_on:
            power_w = float(propulsion_power(w_speed))
            self.energy_j = max(0.0, self.energy_j - power_w * dt)
            self.energy_used_j += power_w * dt
            self.total_bits += rate_mbps * 1.0e6 * dt
        else:
            power_w = 0.0
            self.energy_j = min(E_MAX_JOULES, self.energy_j + 650.0 * dt)

        ee_kb_j = (self.total_bits / 1e3) / max(self.energy_used_j, 1.0) if self.energy_used_j > 1.0 else 0.0
        self.telemetry["uav_1"].update(
            {
                "x": round(gx, 2),
                "y": round(gy, 2),
                "z": round(gz, 2),
                "wx": round(wx, 1),
                "wy": round(wy, 1),
                "wh": round(wh, 1),
                "vx_cmd": 0.0,
                "vy_cmd": 0.0,
                "vz_cmd": 0.0,
                "speed_mps": round(w_speed, 2),
                "power_w": round(power_w, 1),
                "battery_pct": round(100.0 * self.energy_j / E_MAX_JOULES, 1),
                "energy_kj": round(self.energy_used_j / 1000.0, 2),
                "ee_kbit_per_j": round(ee_kb_j, 1),
                "ns3_feedback_active": bool(ns3_state and ns3_state.get("users")),
                "algo": self.active_algo,
            }
        )
        return self.build_metrics_payload(active=False)

    def step_closed_loop(
        self,
        uav_poses: Dict[str, dict],
        iot_telemetry: Optional[dict],
        ns3_state: Optional[dict],
        dt: float = POLICY_DT,
    ) -> Tuple[dict, dict, dict]:
        """
        Compute next 3D UAV target in Gazebo + wireless OFDMA resource allocation (assoc, bw)
        using the currently selected SB3 algorithm (`aspor`, `spor`, `ppo`, `ddpg`, or `fp`).
        """
        pose = uav_poses.get("uav_1", {})
        gx = float(pose.get("x", -65.0))
        gy = float(pose.get("y", -65.0))
        gz = float(pose.get("z", 15.0))
        wx, wy, wh = gazebo_to_wireless(gx, gy, max(10.0, gz))
        uav_wpos = np.array([wx, wy, np.clip(wh, H_MIN_M, H_MAX_M)], dtype=np.float64)

        user_xy, demands, snr_db, ns3_ok, rate_mbps = self._extract_users_from_state(
            uav_wpos, iot_telemetry, ns3_state
        )
        num_users = len(demands)

        algo = self.active_algo
        if algo == "fp":
            next_wpos = INITIAL_UAV_POS.copy()
            v_norm = np.zeros(3, dtype=np.float64)
            assoc = np.ones(num_users, dtype=np.int32)
            bw = np.full(num_users, 1.0 / max(1, num_users), dtype=np.float64)
        elif algo == "aspor":
            model, vn = self.models["aspor"]
            obs, active_idx = build_aspor_obs(uav_wpos, user_xy, demands, snr_db)
            norm_obs = vn.normalize_obs(obs[None, :])
            raw_act = model.predict(norm_obs, deterministic=True)[0][0]
            v_norm, assoc, bw = decode_aspor_action(
                raw_act, active_idx, num_users, demands, snr_db
            )
            # Advance wireless target smoothly (step horizon = 2.0s so Gazebo P-tracker has crisp lead)
            lead_s = 2.5
            next_wpos = np.array(
                [
                    np.clip(uav_wpos[0] + v_norm[0] * V_MAX_MPS * lead_s, 40.0, AREA_SIZE_M - 40.0),
                    np.clip(uav_wpos[1] + v_norm[1] * V_MAX_MPS * lead_s, 40.0, AREA_SIZE_M - 40.0),
                    np.clip(uav_wpos[2] + v_norm[2] * V_MAX_MPS * lead_s * 0.35, H_MIN_M, H_MAX_M),
                ],
                dtype=np.float64,
            )
        else:
            model, vn = self.models[algo]
            obs, active_idx = build_baseline_obs(uav_wpos, user_xy, demands)
            norm_obs = vn.normalize_obs(obs[None, :])
            raw_act = model.predict(norm_obs, deterministic=True)[0][0]
            v_norm, assoc, bw = decode_baseline_action(raw_act, active_idx, num_users)
            lead_s = 2.5
            next_wpos = np.array(
                [
                    np.clip(uav_wpos[0] + v_norm[0] * V_MAX_MPS * lead_s, 40.0, AREA_SIZE_M - 40.0),
                    np.clip(uav_wpos[1] + v_norm[1] * V_MAX_MPS * lead_s, 40.0, AREA_SIZE_M - 40.0),
                    np.clip(uav_wpos[2] + v_norm[2] * V_MAX_MPS * lead_s * 0.35, H_MIN_M, H_MAX_M),
                ],
                dtype=np.float64,
            )

        tgx, tgy, tgz = wireless_to_gazebo(next_wpos[0], next_wpos[1], next_wpos[2])
        w_speed = float(np.hypot(v_norm[0] * V_MAX_MPS, v_norm[1] * V_MAX_MPS))
        motors_on = gz > 0.6
        power_w = float(propulsion_power(w_speed)) if motors_on else 0.0
        if motors_on:
            self.energy_j = max(0.0, self.energy_j - power_w * dt)
            self.energy_used_j += power_w * dt
            self.total_bits += rate_mbps * 1.0e6 * dt

        self.step_count += 1
        ee_kb_j = (self.total_bits / 1e3) / max(self.energy_used_j, 1.0) if self.energy_used_j > 1.0 else 0.0

        targets = {
            "uav_1": {
                "x": round(tgx, 3),
                "y": round(tgy, 3),
                "z": round(tgz, 3),
                "wx": round(float(next_wpos[0]), 1),
                "wy": round(float(next_wpos[1]), 1),
                "wh": round(float(next_wpos[2]), 1),
                "algo": algo,
            }
        }
        resource_alloc = {
            "algo": algo,
            "assoc": assoc.tolist(),
            "bw": [round(float(b), 5) for b in bw],
        }

        self.telemetry["uav_1"] = {
            "x": round(gx, 2),
            "y": round(gy, 2),
            "z": round(gz, 2),
            "wx": round(wx, 1),
            "wy": round(wy, 1),
            "wh": round(float(uav_wpos[2]), 1),
            "target_x": round(tgx, 2),
            "target_y": round(tgy, 2),
            "target_z": round(tgz, 2),
            "target_wx": round(float(next_wpos[0]), 1),
            "target_wy": round(float(next_wpos[1]), 1),
            "target_wh": round(float(next_wpos[2]), 1),
            "ax": round(float(v_norm[0]), 3),
            "ay": round(float(v_norm[1]), 3),
            "az": round(float(v_norm[2]), 3),
            "speed_mps": round(w_speed, 2),
            "power_w": round(power_w, 1),
            "battery_pct": round(100.0 * self.energy_j / E_MAX_JOULES, 1),
            "energy_kj": round(self.energy_used_j / 1000.0, 2),
            "ee_kbit_per_j": round(ee_kb_j, 1),
            "ns3_feedback_active": ns3_ok,
            "algo": algo,
            "step": self.step_count,
        }

        return targets, resource_alloc, self.build_metrics_payload(active=True)

    def build_metrics_payload(self, active: bool) -> dict:
        u = self.telemetry["uav_1"]
        return {
            "active": active,
            "active_algo": self.active_algo,
            "contract": CONTRACT,
            "hashes_verified": self.hashes_verified,
            "ns3_closed_loop": bool(u["ns3_feedback_active"]),
            "checkpoint_steps": self.meta.get("selected_checkpoint_steps", 0),
            "fleet_power_w": u["power_w"],
            "avg_battery_pct": u["battery_pct"],
            "avg_ee_kbit_per_j": u["ee_kbit_per_j"],
            "best_validation": self.meta.get("best_validation", {}),
            "uavs": self.telemetry,
        }

    def close(self):
        for _, vn in self.models.values():
            vn.close()
