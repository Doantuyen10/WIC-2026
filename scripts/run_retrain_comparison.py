#!/usr/bin/env python3
"""
Train a fresh independent SB3 suite (SPOR, PPO, DDPG + FP) into a separate
directory (`ppo_retrain_new/`) without overwriting the original `ppo/` models/results,
then evaluate on the same held-out 30-seed benchmark and print a side-by-side comparison.
"""

import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

import torch
from stable_baselines3 import DDPG, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

PROJECT_DIR = Path("/home/doantuyen/WIC-2026")
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.train_ppo import evaluate_algo_episodes, generate_fp_training_history, train_single_algorithm
from ppo.uav_relay_env import BaselineEmergencyEnv, EPISODE_STEPS


def main():
    parser = argparse.ArgumentParser(description="Retrain fresh SB3 suite into ppo_retrain_new/ for comparison")
    parser.add_argument("--steps", type=int, default=300000, help="Steps per algorithm (default: 300000 = 3000 episodes)")
    parser.add_argument("--n-envs", type=int, default=8, help="Parallel environments for PPO-family")
    parser.add_argument("--eval-freq", type=int, default=10000, help="Eval frequency in steps (100 episodes)")
    parser.add_argument("--seed", type=int, default=2026, help="Fresh random seed for retraining")
    args = parser.parse_args()

    torch.set_num_threads(min(4, os.cpu_count() or 1))

    out_dir = PROJECT_DIR / "ppo_retrain_new"
    models_dir = out_dir / "models"
    results_dir = out_dir / "results"
    models_dir.mkdir(parents=True, exist_ok=True)
    results_dir.mkdir(parents=True, exist_ok=True)

    algos = ("spor", "ppo", "ddpg")
    all_histories = {}
    best_summaries = {}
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

    episode_grid = [pt["episode"] for pt in all_histories["spor"]]
    fp_hist, fp_metrics = generate_fp_training_history(episode_grid, seed=args.seed, ma_window=20)
    all_histories["fp"] = fp_hist
    best_summaries["fp"] = fp_metrics

    (results_dir / "training_histories.json").write_text(
        json.dumps(all_histories, indent=2), encoding="utf-8"
    )
    (results_dir / "best_validation.json").write_text(
        json.dumps(best_summaries, indent=2), encoding="utf-8"
    )

    # Evaluate fresh models on the exact same 30 held-out seeds (seed_base=9000) as original evaluation.json
    print("\n================ HELD-OUT 30-EPISODE EVALUATION (FRESH RETRAIN) ================", flush=True)
    heldout_new = {}
    for algo in ("spor", "ppo", "ddpg", "fp"):
        if algo == "fp":
            res = evaluate_algo_episodes("fp", n_episodes=30, num_users=30, demand_prob=0.5, seed_base=9000)
        else:
            vn = VecNormalize.load(
                str(models_dir / f"vecnorm_{algo}.pkl"),
                DummyVecEnv([lambda: BaselineEmergencyEnv()]),
            )
            vn.training = False
            vn.norm_reward = False
            loader = DDPG if algo == "ddpg" else PPO
            model = loader.load(str(models_dir / f"{algo}_uav.zip"), env=vn, device="cpu")
            res = evaluate_algo_episodes(
                algo, model=model, vecnorm=vn, n_episodes=30, num_users=30, demand_prob=0.5, seed_base=9000
            )
            vn.close()
        heldout_new[algo] = res

    orig_eval = json.loads((PROJECT_DIR / "ppo" / "results" / "evaluation.json").read_text(encoding="utf-8"))
    heldout_old = orig_eval["heldout_30ep_j30_pi05"]

    comp_rows = []
    print("\n================ SIDE-BY-SIDE COMPARISON (ORIGINAL seed=42 vs FRESH seed={}) ================".format(args.seed), flush=True)
    for algo in ("spor", "ppo", "ddpg", "fp"):
        o, n = heldout_old[algo], heldout_new[algo]
        print(
            f"  {algo.upper():5s} | "
            f"Rew: {o['mean_step_reward']:.4f} vs {n['mean_step_reward']:.4f} | "
            f"Rate: {o['sum_rate_mbps']:5.2f} vs {n['sum_rate_mbps']:5.2f} Mbps | "
            f"Rs: {o['service_ratio']*100:5.2f}% vs {n['service_ratio']*100:5.2f}% | "
            f"Dist: {o['avg_service_dist_m']:6.1f} vs {n['avg_service_dist_m']:6.1f} m",
            flush=True,
        )
        comp_rows.append([
            algo.upper(),
            o["mean_step_reward"], n["mean_step_reward"],
            o["sum_rate_mbps"], n["sum_rate_mbps"],
            round(o["service_ratio"] * 100.0, 2), round(n["service_ratio"] * 100.0, 2),
            o["avg_service_dist_m"], n["avg_service_dist_m"],
            o["ee_mbit_per_j"], n["ee_mbit_per_j"],
        ])

    with (results_dir / "comparison_old_vs_new.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow([
            "Algorithm",
            "Orig_Reward", "New_Reward",
            "Orig_Mbps", "New_Mbps",
            "Orig_ServiceRatioPct", "New_ServiceRatioPct",
            "Orig_AvgDistM", "New_AvgDistM",
            "Orig_EE_MbitPerJ", "New_EE_MbitPerJ",
        ])
        w.writerows(comp_rows)

    summary = {
        "seed": args.seed,
        "steps_per_algo": args.steps,
        "wall_seconds": round(time.monotonic() - t_all, 1),
        "heldout_30ep_new": heldout_new,
        "heldout_30ep_orig": heldout_old,
    }
    (results_dir / "evaluation_comparison.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\n[DONE] Fresh retrain & comparison saved to {out_dir} in {summary['wall_seconds']}s", flush=True)


if __name__ == "__main__":
    main()
