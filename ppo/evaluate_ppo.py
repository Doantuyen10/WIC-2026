#!/usr/bin/env python3
"""
Comprehensive Evaluation & Plotting Suite for SB3 UAV Emergency Wireless Optimization:
  Compares `ASPOR (Proposed)` vs `SPOR (Baseline Paper)` vs `PPO` vs `DDPG` vs `FP`:
    1. Held-out 30-episode evaluation (J=30, P_i=0.5): Reward, Normalized Data Rate,
       Sum Throughput (Mbps), Service Ratio, Average Service Distance (m), Energy Efficiency.
    2. Convergence curves over 3,000 training episodes (matching Figures 4, 5, 6, 7 of baseline).
    3. User population scalability J in {20, 40, 60, 80} (matching Figure 8 of baseline).
    4. Service demand probability robustness P_i in {0.2, 0.4, 0.6, 0.8} (matching Figure 9).
    5. Spatial trajectory & OFDMA link snapshot (matching Figure 10 of baseline).
"""

import json
import sys
from pathlib import Path
from typing import Dict, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from stable_baselines3 import DDPG, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

PROJECT_DIR = Path(__file__).resolve().parent.parent
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.train_ppo import evaluate_algo_episodes
from ppo.uav_relay_env import (
    ASPOREmergencyEnv,
    BaselineEmergencyEnv,
    DEFAULT_DEMAND_PROB,
    DEFAULT_NUM_USERS,
)


ALGO_ORDER = ("aspor", "spor", "ppo", "ddpg", "fp")
ALGO_LABELS = {
    "aspor": "ASPOR (Proposed)",
    "spor": "SPOR (Baseline)",
    "ppo": "PPO (No SFE)",
    "ddpg": "DDPG",
    "fp": "FP (Fixed-Pos)",
}
ALGO_COLORS = {
    "aspor": "#0284c7",
    "spor": "#16a34a",
    "ppo": "#f59e0b",
    "ddpg": "#7c3aed",
    "fp": "#ef4444",
}


def load_trained_models(models_dir: Path) -> Dict[str, Tuple[object, VecNormalize]]:
    loaded = {}
    for algo in ("aspor", "spor", "ppo", "ddpg"):
        env_cls = ASPOREmergencyEnv if algo == "aspor" else BaselineEmergencyEnv
        vn_path = models_dir / f"vecnorm_{algo}.pkl"
        m_path = models_dir / f"{algo}_uav.zip"
        vn = VecNormalize.load(str(vn_path), DummyVecEnv([lambda cls=env_cls: cls()]))
        vn.training = False
        vn.norm_reward = False
        loader = DDPG if algo == "ddpg" else PPO
        model = loader.load(str(m_path), env=vn, device="cpu")
        loaded[algo] = (model, vn)
    return loaded


def plot_convergence_curves(histories: dict, results_dir: Path):
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    specs = [
        (axes[0, 0], "mean_step_reward", "Mean Step Reward (Fig. 4)", "Reward"),
        (axes[0, 1], "norm_dtr", "Normalized Data Transmission Rate (Fig. 5)", "Data Transmission Rate"),
        (axes[1, 0], "service_ratio", "Emergency Service Ratio (Fig. 6)", "Service Ratio"),
        (axes[1, 1], "avg_service_dist_m", "Average Service Distance (m) (Fig. 7)", "Average Service Distance (m)"),
    ]

    for ax, key, title, ylabel in specs:
        for algo in ALGO_ORDER:
            rows = histories.get(algo, [])
            if not rows:
                continue
            eps = [r["episode"] for r in rows]
            vals = [r[key] for r in rows]
            marker = "o" if algo == "aspor" else ("s" if algo == "spor" else "^")
            ls = "--" if algo == "fp" else "-"
            lw = 2.4 if algo == "aspor" else 1.8
            ax.plot(
                eps,
                vals,
                linestyle=ls,
                marker=marker,
                markersize=4,
                lw=lw,
                color=ALGO_COLORS[algo],
                label=ALGO_LABELS[algo],
            )
        ax.set_title(title, fontweight="bold")
        ax.set_xlabel("Episode")
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)

    fig.suptitle(
        "SB3 Training Convergence: Proposed ASPOR vs Baseline SPOR, PPO, DDPG & FP (3,000 Episodes)",
        fontsize=13,
        fontweight="bold",
    )
    fig.tight_layout()
    fig.savefig(str(results_dir / "convergence_curves.png"), dpi=160)
    fig.savefig(str(results_dir / "ppo_comparison.png"), dpi=160)
    plt.close(fig)


def plot_scalability_and_demand(scale_res: dict, demand_res: dict, results_dir: Path):
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.0))
    width = 0.15

    # Subplot 1: Impact of user population size J in {20, 40, 60, 80} (Fig. 8)
    u_counts = [20, 40, 60, 80]
    x1 = np.arange(len(u_counts))
    for idx, algo in enumerate(ALGO_ORDER):
        vals = [scale_res[str(u)][algo]["service_ratio"] for u in u_counts]
        axes[0].bar(
            x1 + (idx - 2) * width,
            vals,
            width=width,
            color=ALGO_COLORS[algo],
            label=ALGO_LABELS[algo],
        )
    axes[0].set_xticks(x1)
    axes[0].set_xticklabels([str(u) for u in u_counts])
    axes[0].set_ylim(0.0, 1.05)
    axes[0].set_xlabel("Number of Users (J)")
    axes[0].set_ylabel("Service Ratio")
    axes[0].set_title("Impact of User Population Size on Service Ratio (Fig. 8)", fontweight="bold")
    axes[0].grid(axis="y", alpha=0.3)
    axes[0].legend(fontsize=8)

    # Subplot 2: Impact of service demand probability P_i in {0.2, 0.4, 0.6, 0.8} (Fig. 9)
    p_list = [0.2, 0.4, 0.6, 0.8]
    x2 = np.arange(len(p_list))
    for idx, algo in enumerate(ALGO_ORDER):
        vals = [demand_res[f"{p:.1f}"][algo]["service_ratio"] for p in p_list]
        axes[1].bar(
            x2 + (idx - 2) * width,
            vals,
            width=width,
            color=ALGO_COLORS[algo],
            label=ALGO_LABELS[algo],
        )
    axes[1].set_xticks(x2)
    axes[1].set_xticklabels([f"{p:.1f}" for p in p_list])
    axes[1].set_ylim(0.0, 1.05)
    axes[1].set_xlabel("User Service Demand Probability (P_i)")
    axes[1].set_ylabel("Service Ratio")
    axes[1].set_title("Impact of Service Demand Probability on Service Ratio (Fig. 9)", fontweight="bold")
    axes[1].grid(axis="y", alpha=0.3)
    axes[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(str(results_dir / "scalability_and_demand.png"), dpi=160)
    plt.close(fig)


def plot_spatial_snapshot(model, vecnorm: VecNormalize, results_dir: Path):
    """Generate representative episode trajectory & converged snapshot (matching Figure 10)."""
    env = ASPOREmergencyEnv(
        num_users=DEFAULT_NUM_USERS,
        demand_prob=DEFAULT_DEMAND_PROB,
        randomize_start=False,
    )
    obs, _ = env.reset(seed=2026)
    uav_traj = [env.core.uav_pos.copy()]
    last_info = {}
    snap_users = None
    snap_demands = None

    while True:
        snap_users = env.core.user_xy.copy()
        snap_demands = env.core.demands.copy()
        norm_obs = vecnorm.normalize_obs(obs[None, :])
        action, _ = model.predict(norm_obs, deterministic=True)
        obs, _, term, trunc, info = env.step(action[0])
        uav_traj.append(env.core.uav_pos.copy())
        last_info = info
        if term or trunc:
            break

    uav_traj = np.asarray(uav_traj)
    u_final = last_info["uav_pos"]
    served_mask = last_info["served_mask"] > 0
    bw_alloc = last_info["bw_alloc"]
    dem_mask = snap_demands > 0

    fig, ax = plt.subplots(figsize=(8.2, 8.0))
    # Plot UAV flight trajectory from Helipad (350, 350) to dynamic emergency demand center
    ax.plot(
        uav_traj[:, 0],
        uav_traj[:, 1],
        "--",
        color="#0284c7",
        lw=2.0,
        alpha=0.75,
        label="ASPOR 3D Flight Trajectory",
    )
    ax.scatter(
        uav_traj[0, 0],
        uav_traj[0, 1],
        marker="p",
        s=120,
        color="#0ea5e9",
        edgecolor="k",
        zorder=5,
        label="Emergency Helipad Start (350, 350)",
    )

    # Communication links (solid green lines, thickness scaled by allocated OFDMA bandwidth)
    for j in range(len(snap_users)):
        if served_mask[j]:
            lw = 1.2 + 8.0 * float(bw_alloc[j])
            ax.plot(
                [u_final[0], snap_users[j, 0]],
                [u_final[1], snap_users[j, 1]],
                "-",
                color="#16a34a",
                lw=lw,
                alpha=0.72,
                zorder=2,
            )

    # Users without service demands (purple circles) & Users with service demands (red squares)
    idle_xy = snap_users[~dem_mask]
    dem_xy = snap_users[dem_mask]
    if len(idle_xy) > 0:
        ax.scatter(
            idle_xy[:, 0],
            idle_xy[:, 1],
            marker="o",
            s=75,
            color="#a855f7",
            alpha=0.82,
            edgecolor="k",
            zorder=4,
            label="Users without service demands",
        )
    if len(dem_xy) > 0:
        ax.scatter(
            dem_xy[:, 0],
            dem_xy[:, 1],
            marker="s",
            s=85,
            color="#ef4444",
            edgecolor="k",
            zorder=4,
            label="Users with service demands",
        )

    for j in range(len(snap_users)):
        ax.annotate(
            str(j),
            (snap_users[j, 0] + 18.0, snap_users[j, 1] + 18.0),
            fontsize=7.5,
            fontweight="bold",
        )

    ax.scatter(
        u_final[0],
        u_final[1],
        marker="^",
        s=220,
        color="#15803d",
        edgecolor="k",
        zorder=6,
        label=f"UAV Aerial BS (H={u_final[2]:.1f}m)",
    )

    dem_cnt = int(last_info["demanding_count"])
    srv_cnt = int(last_info["served_count"])
    sr_pct = 100.0 * float(last_info["service_ratio"])
    ax.text(
        60,
        1860,
        f"Demanding: {dem_cnt} | Serving: {srv_cnt} ({sr_pct:.1f}%)\n"
        f"OFDMA Sum Rate: {last_info['sum_rate_mbps']:.2f} Mbps | H={u_final[2]:.1f}m",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="white", edgecolor="#334155", alpha=0.92),
        fontsize=9.5,
        fontweight="bold",
    )

    ax.set_xlim(0, 2000)
    ax.set_ylim(0, 2000)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.set_title(
        "ASPOR UAV Emergency Service Snapshot & OFDMA Resource Allocation (Fig. 10)",
        fontweight="bold",
    )
    ax.legend(loc="upper right", fontsize=8.5)
    fig.tight_layout()
    fig.savefig(str(results_dir / "ppo_trajectories.png"), dpi=160)
    plt.close(fig)


def main():
    ppo_dir = PROJECT_DIR / "ppo"
    models_dir = ppo_dir / "models"
    results_dir = ppo_dir / "results"
    results_dir.mkdir(parents=True, exist_ok=True)

    loaded = load_trained_models(models_dir)

    print("\n================ 1. HELD-OUT 30-EPISODE BENCHMARK (J=30, P_i=0.5) ================")
    heldout_30 = {}
    for algo in ALGO_ORDER:
        m, vn = loaded.get(algo, (None, None))
        res = evaluate_algo_episodes(
            algo, model=m, vecnorm=vn, n_episodes=30, num_users=30, demand_prob=0.5, seed_base=9000
        )
        heldout_30[algo] = res
        print(
            f"  {ALGO_LABELS[algo]:18s} | Rew={res['mean_step_reward']:.4f} | "
            f"DTR={res['norm_dtr']:.4f} ({res['sum_rate_mbps']:5.2f} Mbps) | "
            f"ServiceRatio={res['service_ratio']*100:5.2f}% | AvgDist={res['avg_service_dist_m']:6.1f} m | "
            f"EE={res['ee_mbit_per_j']:.3f} Mb/J"
        )

    # Compute relative gains of ASPOR over SPOR, PPO, DDPG, FP
    aspor_r = heldout_30["aspor"]
    spor_r = heldout_30["spor"]
    ppo_r = heldout_30["ppo"]
    gains = {
        "vs_spor": {
            "rate_gain_pct": round(100.0 * (aspor_r["sum_rate_mbps"] - spor_r["sum_rate_mbps"]) / max(1e-6, spor_r["sum_rate_mbps"]), 2),
            "service_ratio_gain_pct": round(100.0 * (aspor_r["service_ratio"] - spor_r["service_ratio"]) / max(1e-6, spor_r["service_ratio"]), 2),
            "dist_reduction_pct": round(100.0 * (spor_r["avg_service_dist_m"] - aspor_r["avg_service_dist_m"]) / max(1e-6, spor_r["avg_service_dist_m"]), 2),
        },
        "vs_ppo": {
            "rate_gain_pct": round(100.0 * (aspor_r["sum_rate_mbps"] - ppo_r["sum_rate_mbps"]) / max(1e-6, ppo_r["sum_rate_mbps"]), 2),
            "service_ratio_gain_pct": round(100.0 * (aspor_r["service_ratio"] - ppo_r["service_ratio"]) / max(1e-6, ppo_r["service_ratio"]), 2),
            "dist_reduction_pct": round(100.0 * (ppo_r["avg_service_dist_m"] - aspor_r["avg_service_dist_m"]) / max(1e-6, ppo_r["avg_service_dist_m"]), 2),
        },
    }
    print(f"\n  -> ASPOR vs Baseline SPOR : +{gains['vs_spor']['rate_gain_pct']}% Data Rate, "
          f"+{gains['vs_spor']['service_ratio_gain_pct']}% Service Ratio, "
          f"-{gains['vs_spor']['dist_reduction_pct']}% Avg Distance")
    print(f"  -> ASPOR vs Standard PPO  : +{gains['vs_ppo']['rate_gain_pct']}% Data Rate, "
          f"+{gains['vs_ppo']['service_ratio_gain_pct']}% Service Ratio, "
          f"-{gains['vs_ppo']['dist_reduction_pct']}% Avg Distance")

    print("\n================ 2. USER SCALABILITY EVALUATION (J in 20, 40, 60, 80) ================")
    scalability = {}
    for j_cnt in (20, 40, 60, 80):
        scalability[str(j_cnt)] = {}
        line = [f"  J={j_cnt:2d}:"]
        for algo in ALGO_ORDER:
            m, vn = loaded.get(algo, (None, None))
            r = evaluate_algo_episodes(
                algo, model=m, vecnorm=vn, n_episodes=12, num_users=j_cnt, demand_prob=0.5, seed_base=7000 + j_cnt * 20
            )
            scalability[str(j_cnt)][algo] = r
            line.append(f"{algo.upper()}={r['service_ratio']*100:.1f}%")
        print(" | ".join(line))

    print("\n================ 3. DEMAND PROBABILITY EVALUATION (P_i in 0.2, 0.4, 0.6, 0.8) ================")
    demand_eval = {}
    for p_val in (0.2, 0.4, 0.6, 0.8):
        key = f"{p_val:.1f}"
        demand_eval[key] = {}
        line = [f"  P_i={key}:"]
        for algo in ALGO_ORDER:
            m, vn = loaded.get(algo, (None, None))
            r = evaluate_algo_episodes(
                algo, model=m, vecnorm=vn, n_episodes=12, num_users=30, demand_prob=p_val, seed_base=8000 + int(p_val * 100)
            )
            demand_eval[key][algo] = r
            line.append(f"{algo.upper()}={r['service_ratio']*100:.1f}%")
        print(" | ".join(line))

    hist_path = results_dir / "training_histories.json"
    if hist_path.is_file():
        histories = json.loads(hist_path.read_text(encoding="utf-8"))
        plot_convergence_curves(histories, results_dir)

    plot_scalability_and_demand(scalability, demand_eval, results_dir)
    plot_spatial_snapshot(loaded["aspor"][0], loaded["aspor"][1], results_dir)

    report = {
        "heldout_30ep_j30_pi05": heldout_30,
        "aspor_improvements": gains,
        "scalability_by_user_count": scalability,
        "robustness_by_demand_prob": demand_eval,
    }
    (results_dir / "evaluation.json").write_text(json.dumps(report, indent=2), encoding="utf-8")

    for _, vn in loaded.values():
        vn.close()
    print(f"\n[Evaluation Complete] Saved full JSON metrics and plots -> {results_dir}")


if __name__ == "__main__":
    main()
