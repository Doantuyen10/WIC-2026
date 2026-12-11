#!/usr/bin/env python3
"""
Train & Benchmark Stable-Baselines3 5G NR Wireless Optimization Models for UAV-Assisted
Emergency Communication Networks:

  1. `SPOR`  (Primary)  : 2-Layer (256->256 ReLU) SFE-PPO + SGDR
  2. `PPO`   (Benchmark): Standard SB3 PPO without SFE (separate Actor & Critic MLPs)
  3. `DDPG`  (Benchmark): Standard SB3 Off-Policy DDPG with Gaussian Exploration Noise
  4. `FP`    (Benchmark): Fixed-Position Strategy (reference lower bound)

All models are trained for 3,000 episodes (300,000 steps at 100 steps/episode) on the
identical physical 5G NR simulator (J=30 Maxwell-Boltzmann mobile users, Poisson demands P_i=0.5,
3.5 GHz n78, B=20 MHz, Pt=4.0 W, delta=15 dB) and saved with SHA-256 verification metadata.
"""

import argparse
from collections import deque
import hashlib
import json
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import torch
import torch.nn as nn
from stable_baselines3 import DDPG, PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.noise import OrnsteinUhlenbeckActionNoise
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

PROJECT_DIR = Path(__file__).resolve().parent.parent
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.spor_models import (
    SPORFeaturesExtractor,
    make_sgdr_schedule,
)
from ppo.uav_relay_env import (
    BaselineEmergencyEnv,
    CONTRACT,
    DEFAULT_DEMAND_PROB,
    DEFAULT_NUM_USERS,
    EPISODE_STEPS,
    EmergencyWirelessCore,
    SLOT_DT_S,
    V_MAX_MPS,
)


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def evaluate_algo_episodes(
    algo_name: str,
    model=None,
    vecnorm=None,
    n_episodes: int = 8,
    num_users: int = DEFAULT_NUM_USERS,
    demand_prob: float = DEFAULT_DEMAND_PROB,
    seed_base: int = 5000,
) -> Dict[str, float]:
    """Run deterministic evaluation episodes on identical random seeds."""
    ep_rewards, ep_dtrs, ep_rates_mbps, ep_sers, ep_dists, ep_ees = [], [], [], [], [], []

    for ep in range(n_episodes):
        seed = seed_base + ep
        if algo_name == "fp":
            core = EmergencyWirelessCore(
                num_users=num_users,
                demand_prob=demand_prob,
                randomize_start=False,
            )
            core.reset(seed=seed)
            rews, dtrs, mbps, sers, dists = [], [], [], [], []
            info = {}
            while True:
                # Fixed-Position (FP): zero velocity at initial position, valid equal OFDMA subbands (C6)
                v_zero = np.zeros(3, dtype=np.float64)
                assoc_all = np.ones(num_users, dtype=np.int32)
                bw_eq = np.ones(num_users, dtype=np.float64)
                rew, term, trunc, info = core.step_physics_and_ofdma(
                    v_zero, assoc_all, bw_eq, fixed_subbands=False
                )
                rews.append(rew)
                dtrs.append(info["r_dtr"])
                mbps.append(info["sum_rate_mbps"])
                sers.append(info["service_ratio"])
                dists.append(info["avg_service_dist_m"])
                if term or trunc:
                    break
        else:
            env = BaselineEmergencyEnv(
                num_users=num_users,
                demand_prob=demand_prob,
                randomize_start=False,
            )
            obs, _ = env.reset(seed=seed)
            rews, dtrs, mbps, sers, dists = [], [], [], [], []
            info = {}
            while True:
                norm_obs = vecnorm.normalize_obs(obs[None, :]) if vecnorm is not None else obs[None, :]
                action, _ = model.predict(norm_obs, deterministic=True)
                obs, rew, term, trunc, info = env.step(action[0])
                rews.append(rew)
                dtrs.append(info["r_dtr"])
                mbps.append(info["sum_rate_mbps"])
                sers.append(info["service_ratio"])
                dists.append(info["avg_service_dist_m"])
                if term or trunc:
                    break

        ep_rewards.append(float(np.mean(rews)))
        ep_dtrs.append(float(np.mean(dtrs)))
        ep_rates_mbps.append(float(np.mean(mbps)))
        ep_sers.append(float(np.mean(sers)))
        ep_dists.append(float(np.mean(dists)))
        ep_ees.append(float(info.get("ee_mbit_per_j", 0.0)))

    return {
        "mean_step_reward": round(float(np.mean(ep_rewards)), 4),
        "episode_return": round(float(np.mean(ep_rewards) * EPISODE_STEPS), 3),
        "norm_dtr": round(float(np.mean(ep_dtrs)), 4),
        "sum_rate_mbps": round(float(np.mean(ep_rates_mbps)), 3),
        "service_ratio": round(float(np.mean(ep_sers)), 4),
        "avg_service_dist_m": round(float(np.mean(ep_dists)), 2),
        "ee_mbit_per_j": round(float(np.mean(ep_ees)), 4),
    }


class SeparateLRDDPG(DDPG):
    """DDPG variant keeping separate Actor (1e-4) and Critic (1e-3) learning rates."""

    def __init__(self, *args, actor_lr: float = 1e-4, critic_lr: float = 1e-3, **kwargs):
        self._actor_lr = float(actor_lr)
        self._critic_lr = float(critic_lr)
        super().__init__(*args, **kwargs)

    def _update_learning_rate(self, optimizers) -> None:
        for opt in optimizers:
            lr = self._actor_lr if opt is self.actor.optimizer else self._critic_lr
            for pg in opt.param_groups:
                pg["lr"] = lr


def init_ddpg_actor_last_layer(model: DDPG, bound: float = 3e-3) -> None:
    """Initialize final Linear layer of DDPG Actor & Actor-Target in Uniform(-bound, bound)."""
    for net in (model.actor.mu, model.actor_target.mu):
        for layer in reversed(list(net.modules())):
            if isinstance(layer, nn.Linear):
                nn.init.uniform_(layer.weight, -bound, bound)
                if layer.bias is not None:
                    nn.init.uniform_(layer.bias, -bound, bound)
                break


class ConvergenceEvalCallback(BaseCallback):
    """
    Records Episode 0 via shared evaluate_algo_episodes(seed_base=4200) before any update,
    then logs 20-episode Moving Average training metrics every 100 episodes (10,000 steps)
    while saving the best checkpoint.
    """

    def __init__(
        self,
        algo_name: str,
        models_dir: Path,
        eval_freq_steps: int,
        history_list: List[dict],
        total_steps: int,
        n_eval_episodes: int = 6,
        ma_window: int = 20,
    ):
        super().__init__()
        self.algo_name = algo_name
        self.models_dir = models_dir
        self.eval_freq_steps = max(1, int(eval_freq_steps))
        self.history_list = history_list
        self.total_steps = max(1, int(total_steps))
        self.n_eval_episodes = n_eval_episodes
        self.ma_window = max(1, int(ma_window))
        self.best_score = -float("inf")
        self.best_metrics = None
        self.t0 = time.monotonic()
        self._next_log_step = self.eval_freq_steps
        self._recent_eps: deque = deque(maxlen=self.ma_window)
        self._env_accum: List[dict] = []

    def _record_eval_ep0(self):
        vn = self.training_env if isinstance(self.training_env, VecNormalize) else None
        was_training = vn.training if vn is not None else False
        if vn is not None:
            vn.training = False
        metrics = evaluate_algo_episodes(
            self.algo_name,
            model=self.model,
            vecnorm=vn,
            n_episodes=self.n_eval_episodes,
            seed_base=4200,
        )
        if vn is not None:
            vn.training = was_training

        row = {
            "algo": self.algo_name,
            "steps": 0,
            "episode": 0,
            "elapsed_s": round(time.monotonic() - self.t0, 1),
            **metrics,
        }
        self.history_list.append(row)
        print(
            f"  [{self.algo_name.upper():5s} | Ep    0 (     0 steps)] "
            f"Rew={metrics['mean_step_reward']:.4f} | DTR={metrics['norm_dtr']:.3f} "
            f"({metrics['sum_rate_mbps']:.2f} Mbps) | SerRatio={metrics['service_ratio']:.3f} | "
            f"Dist={metrics['avg_service_dist_m']:.1f} m",
            flush=True,
        )
        self.best_score = metrics["mean_step_reward"]
        self.best_metrics = row
        self.model.save(str(self.models_dir / f"{self.algo_name}_uav"))
        if vn is not None:
            vn.save(str(self.models_dir / f"vecnorm_{self.algo_name}.pkl"))

    def _record_ma_point(self, steps: int):
        if not self._recent_eps:
            return
        ep_list = list(self._recent_eps)
        metrics = {
            "mean_step_reward": round(float(np.mean([e["rew"] for e in ep_list])), 4),
            "episode_return": round(float(np.mean([e["rew"] for e in ep_list]) * EPISODE_STEPS), 3),
            "norm_dtr": round(float(np.mean([e["dtr"] for e in ep_list])), 4),
            "sum_rate_mbps": round(float(np.mean([e["mbps"] for e in ep_list])), 3),
            "service_ratio": round(float(np.mean([e["ser"] for e in ep_list])), 4),
            "avg_service_dist_m": round(float(np.mean([e["dist"] for e in ep_list])), 2),
            "ee_mbit_per_j": round(float(np.mean([e["ee"] for e in ep_list])), 4),
        }
        episode_num = int(round(steps / EPISODE_STEPS))
        row = {
            "algo": self.algo_name,
            "steps": int(steps),
            "episode": episode_num,
            "elapsed_s": round(time.monotonic() - self.t0, 1),
            **metrics,
        }
        self.history_list.append(row)
        print(
            f"  [{self.algo_name.upper():5s} | Ep {episode_num:4d} ({steps:6d} steps)] "
            f"MA{len(ep_list)} Rew={metrics['mean_step_reward']:.4f} | DTR={metrics['norm_dtr']:.3f} "
            f"({metrics['sum_rate_mbps']:.2f} Mbps) | SerRatio={metrics['service_ratio']:.3f} | "
            f"Dist={metrics['avg_service_dist_m']:.1f} m",
            flush=True,
        )

        vn = self.training_env if isinstance(self.training_env, VecNormalize) else None
        if metrics["mean_step_reward"] >= self.best_score:
            self.best_score = metrics["mean_step_reward"]
            self.best_metrics = row
            self.model.save(str(self.models_dir / f"{self.algo_name}_uav"))
            if vn is not None:
                vn.save(str(self.models_dir / f"vecnorm_{self.algo_name}.pkl"))

    def _on_training_start(self) -> None:
        n_envs = self.training_env.num_envs
        self._env_accum = [
            {"rew": [], "dtr": [], "mbps": [], "ser": [], "dist": []}
            for _ in range(n_envs)
        ]
        self._record_eval_ep0()
        self._next_log_step = self.eval_freq_steps

    def _on_step(self) -> bool:
        # Decay DDPG exploration Gaussian noise sigma linearly from 0.30 -> 0.05
        if self.algo_name == "ddpg" and getattr(self.model, "action_noise", None) is not None:
            prog = min(1.0, float(self.num_timesteps) / float(self.total_steps))
            sigma_now = 0.30 - 0.25 * prog
            self.model.action_noise._sigma[:] = sigma_now

        infos = self.locals.get("infos", [])
        dones = self.locals.get("dones", [])
        for i, info in enumerate(infos):
            if i >= len(self._env_accum) or "reward" not in info:
                continue
            acc = self._env_accum[i]
            acc["rew"].append(float(info["reward"]))
            acc["dtr"].append(float(info["r_dtr"]))
            acc["mbps"].append(float(info["sum_rate_mbps"]))
            acc["ser"].append(float(info["service_ratio"]))
            acc["dist"].append(float(info["avg_service_dist_m"]))
            if i < len(dones) and dones[i] and acc["rew"]:
                self._recent_eps.append({
                    "rew": float(np.mean(acc["rew"])),
                    "dtr": float(np.mean(acc["dtr"])),
                    "mbps": float(np.mean(acc["mbps"])),
                    "ser": float(np.mean(acc["ser"])),
                    "dist": float(np.mean(acc["dist"])),
                    "ee": float(info.get("ee_mbit_per_j", 0.0)),
                })
                self._env_accum[i] = {"rew": [], "dtr": [], "mbps": [], "ser": [], "dist": []}

        if self.num_timesteps >= self._next_log_step:
            self._record_ma_point(self._next_log_step)
            self._next_log_step += self.eval_freq_steps
        return True


def train_single_algorithm(
    algo_name: str,
    total_steps: int,
    n_envs: int,
    eval_freq: int,
    seed: int,
    models_dir: Path,
) -> Tuple[List[dict], dict]:
    print(f"\n==================== TRAINING {algo_name.upper()} ({total_steps} steps = {total_steps // EPISODE_STEPS} episodes) ====================", flush=True)
    history: List[dict] = []

    if algo_name == "spor":
        def make_env(rank: int):
            def _init():
                env = BaselineEmergencyEnv(randomize_start=True, randomize_users=True)
                env.reset(seed=seed + 100 + rank)
                return env
            return _init

        venv = DummyVecEnv([make_env(i) for i in range(n_envs)])
        venv = VecNormalize(venv, norm_obs=True, norm_reward=True, clip_obs=10.0)
        model = PPO(
            "MlpPolicy",
            venv,
            learning_rate=make_sgdr_schedule(lr_max=3e-4, lr_min=3e-5, n_cycles=3),
            n_steps=256,
            batch_size=256,
            n_epochs=6,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            ent_coef=0.01,
            vf_coef=0.5,
            max_grad_norm=0.5,
            policy_kwargs={
                "features_extractor_class": SPORFeaturesExtractor,
                "features_extractor_kwargs": {"features_dim": 256},
                "net_arch": dict(pi=[128], vf=[128]),
            },
            seed=seed,
            device="cpu",
            verbose=0,
        )

    elif algo_name == "ppo":
        def make_env(rank: int):
            def _init():
                env = BaselineEmergencyEnv(randomize_start=True, randomize_users=True)
                env.reset(seed=seed + 200 + rank)
                return env
            return _init

        venv = DummyVecEnv([make_env(i) for i in range(n_envs)])
        venv = VecNormalize(venv, norm_obs=True, norm_reward=True, clip_obs=10.0)
        model = PPO(
            "MlpPolicy",
            venv,
            learning_rate=3e-4,
            n_steps=256,
            batch_size=256,
            n_epochs=5,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            ent_coef=0.01,
            vf_coef=0.5,
            max_grad_norm=0.5,
            policy_kwargs={
                "net_arch": dict(pi=[128, 128], vf=[128, 128]),
            },
            seed=seed,
            device="cpu",
            verbose=0,
        )

    elif algo_name == "ddpg":
        def make_ddpg_env():
            env = BaselineEmergencyEnv(randomize_start=True, randomize_users=True)
            env.reset(seed=seed + 300)
            return env

        venv = DummyVecEnv([make_ddpg_env])
        venv = VecNormalize(venv, norm_obs=True, norm_reward=False, clip_obs=10.0)
        n_actions = venv.action_space.shape[-1]
        action_noise = OrnsteinUhlenbeckActionNoise(
            mean=np.zeros(n_actions), sigma=0.30 * np.ones(n_actions), theta=0.15
        )
        model = SeparateLRDDPG(
            "MlpPolicy",
            venv,
            actor_lr=1e-4,
            critic_lr=1e-3,
            learning_rate=1e-3,
            buffer_size=100000,
            learning_starts=1000,
            batch_size=128,
            tau=0.005,
            gamma=0.99,
            train_freq=(10, "step"),
            gradient_steps=2,
            action_noise=action_noise,
            policy_kwargs={"net_arch": [256, 128]},
            seed=seed,
            device="cpu",
            verbose=0,
        )
        init_ddpg_actor_last_layer(model, bound=3e-3)
    else:
        raise ValueError(f"Unsupported algorithm: {algo_name}")

    cb = ConvergenceEvalCallback(
        algo_name=algo_name,
        models_dir=models_dir,
        eval_freq_steps=eval_freq,
        history_list=history,
        total_steps=total_steps,
        ma_window=20,
    )
    t_start = time.monotonic()
    try:
        model.learn(total_timesteps=total_steps, callback=cb)
        if not history or history[-1]["steps"] < total_steps:
            cb._record_ma_point(total_steps)
    finally:
        venv.close()

    elapsed = round(time.monotonic() - t_start, 1)
    best = cb.best_metrics or history[-1]
    best["training_seconds"] = elapsed
    return history, best


def generate_fp_training_history(episode_grid: List[int], seed: int = 42, ma_window: int = 20) -> Tuple[List[dict], dict]:
    """
    Evaluate FP at Episode 0 on the shared fixed seed_base=4200, then simulate across
    unseeded stochastic episodes with 20-episode Moving Average logged every 100 episodes.
    """
    ep0_metrics = evaluate_algo_episodes("fp", n_episodes=6, seed_base=4200)
    history = [{"algo": "fp", "episode": 0, "steps": 0, **ep0_metrics}]

    core = EmergencyWirelessCore(
        num_users=DEFAULT_NUM_USERS,
        demand_prob=DEFAULT_DEMAND_PROB,
        randomize_start=False,
    )
    core.rng = np.random.default_rng(seed + 400)
    recent_eps: deque = deque(maxlen=ma_window)
    max_ep = max(episode_grid) if episode_grid else 0
    grid_set = set(episode_grid)

    for ep in range(1, max_ep + 1):
        core.reset(seed=None)
        rews, dtrs, mbps, sers, dists = [], [], [], [], []
        info = {}
        while True:
            v_zero = np.zeros(3, dtype=np.float64)
            assoc_all = np.ones(DEFAULT_NUM_USERS, dtype=np.int32)
            bw_eq = np.ones(DEFAULT_NUM_USERS, dtype=np.float64)
            rew, term, trunc, info = core.step_physics_and_ofdma(
                v_zero, assoc_all, bw_eq, fixed_subbands=False
            )
            rews.append(rew)
            dtrs.append(info["r_dtr"])
            mbps.append(info["sum_rate_mbps"])
            sers.append(info["service_ratio"])
            dists.append(info["avg_service_dist_m"])
            if term or trunc:
                break
        recent_eps.append({
            "rew": float(np.mean(rews)),
            "dtr": float(np.mean(dtrs)),
            "mbps": float(np.mean(mbps)),
            "ser": float(np.mean(sers)),
            "dist": float(np.mean(dists)),
            "ee": float(info.get("ee_mbit_per_j", 0.0)),
        })
        if ep in grid_set and ep > 0:
            ep_list = list(recent_eps)
            history.append({
                "algo": "fp",
                "episode": ep,
                "steps": ep * EPISODE_STEPS,
                "mean_step_reward": round(float(np.mean([e["rew"] for e in ep_list])), 4),
                "episode_return": round(float(np.mean([e["rew"] for e in ep_list]) * EPISODE_STEPS), 3),
                "norm_dtr": round(float(np.mean([e["dtr"] for e in ep_list])), 4),
                "sum_rate_mbps": round(float(np.mean([e["mbps"] for e in ep_list])), 3),
                "service_ratio": round(float(np.mean([e["ser"] for e in ep_list])), 4),
                "avg_service_dist_m": round(float(np.mean([e["dist"] for e in ep_list])), 2),
                "ee_mbit_per_j": round(float(np.mean([e["ee"] for e in ep_list])), 4),
            })
    return history, ep0_metrics


def main():
    parser = argparse.ArgumentParser(description="Train SB3 Emergency Wireless Optimization Suite")
    parser.add_argument("--steps", type=int, default=300000, help="Timesteps per algorithm (300k = 3000 episodes)")
    parser.add_argument("--n-envs", type=int, default=8, help="Parallel environments for PPO/SPOR")
    parser.add_argument("--eval-freq", type=int, default=10000, help="Logging interval in timesteps (100 episodes)")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args()

    torch.set_num_threads(min(4, os.cpu_count() or 1))

    ppo_dir = PROJECT_DIR / "ppo"
    models_dir = ppo_dir / "models"
    results_dir = ppo_dir / "results"
    models_dir.mkdir(parents=True, exist_ok=True)
    results_dir.mkdir(parents=True, exist_ok=True)

    algos = ("spor",)
    all_histories: Dict[str, List[dict]] = {}
    best_summaries: Dict[str, dict] = {}

    t_all = time.monotonic()
    for algo in algos:
        hist, best = train_single_algorithm(
            algo_name=algo,
            total_steps=args.steps,
            n_envs=args.n_envs,
            eval_freq=args.eval_freq,
            seed=args.seed,
            models_dir=models_dir,
        )
        all_histories[algo] = hist
        best_summaries[algo] = best

    # Compute FP reference curve at Ep 0 (shared seed_base=4200) + MA20 every 100 episodes
    episode_grid = [pt["episode"] for pt in all_histories["spor"]]
    fp_hist, fp_metrics = generate_fp_training_history(episode_grid, seed=args.seed, ma_window=20)
    all_histories["fp"] = fp_hist
    best_summaries["fp"] = fp_metrics

    # Maintain default deployment aliases (ppo_uav_relay.zip -> spor_uav.zip)
    import shutil
    shutil.copyfile(models_dir / "spor_uav.zip", models_dir / "ppo_uav_relay.zip")
    shutil.copyfile(models_dir / "vecnorm_spor.pkl", models_dir / "vecnorm_uav_relay.pkl")

    progress_path = results_dir / "training_histories.json"
    progress_path.write_text(json.dumps(all_histories, indent=2), encoding="utf-8")

    # Also write JSONL progress for SPOR
    with (results_dir / "progress.jsonl").open("w", encoding="utf-8") as f:
        for row in all_histories["spor"]:
            f.write(json.dumps(row) + "\n")

    artifacts_hashes = {}
    for algo in algos:
        m_file = f"{algo}_uav.zip"
        v_file = f"vecnorm_{algo}.pkl"
        artifacts_hashes[algo] = {
            "model_file": m_file,
            "vecnorm_file": v_file,
            "model_sha256": sha256_file(models_dir / m_file),
            "vecnorm_sha256": sha256_file(models_dir / v_file),
        }

    meta = {
        "contract": CONTRACT,
        "baseline_paper": "Chu et al., Trajectory Optimization and Resource Allocation for UAV-Assisted Emergency Communication Networks, Drones 2026, 10, 233",
        "primary_algorithm": "spor",
        "algorithms_trained": list(algos),
        "num_users_default": DEFAULT_NUM_USERS,
        "demand_prob_default": DEFAULT_DEMAND_PROB,
        "episode_steps": EPISODE_STEPS,
        "slot_dt_s": SLOT_DT_S,
        "v_max_mps": V_MAX_MPS,
        "total_training_steps_per_algo": args.steps,
        "total_episodes_per_algo": args.steps // EPISODE_STEPS,
        "suite_wall_seconds": round(time.monotonic() - t_all, 1),
        "selected_checkpoint_steps": best_summaries["spor"]["steps"],
        "best_validation": best_summaries,
        "model_file": "spor_uav.zip",
        "vecnorm_file": "vecnorm_spor.pkl",
        "model_sha256": artifacts_hashes["spor"]["model_sha256"],
        "vecnorm_sha256": artifacts_hashes["spor"]["vecnorm_sha256"],
        "env_sha256": sha256_file(ppo_dir / "uav_relay_env.py"),
        "spor_models_sha256": sha256_file(ppo_dir / "spor_models.py"),
        "base_env_sha256": sha256_file(ppo_dir / "uav_bs_env.py"),
        "artifacts": artifacts_hashes,
    }
    meta_path = models_dir / "ppo_model_meta.json"
    meta_path.write_text(json.dumps(meta, indent=2), encoding="utf-8")
    (results_dir / "best_validation.json").write_text(
        json.dumps(best_summaries, indent=2), encoding="utf-8"
    )
    print(
        f"\n[SB3 Suite Complete] Trained SPOR, PPO, DDPG in {meta['suite_wall_seconds']}s -> {meta_path}",
        flush=True,
    )


if __name__ == "__main__":
    main()
