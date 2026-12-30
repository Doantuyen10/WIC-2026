#!/usr/bin/env python3
"""
Standalone Comparison Tool: Direct Military Vehicle 5G (`vehicle_direct`)
vs. UAV-gNB + SPOR (`uav_spor`) over the live compiled C++ NS-3 5G NR server.

Evaluates both modes on identical random seeds (Maxwell-Boltzmann mobility,
Poisson traffic arrivals, and 3GPP TR 38.901 UMa urban NLoS channel) across
configurable user counts, and outputs:
  - Terminal summary table
  - comparison_summary.json
  - comparison_summary.csv
  - comparison_vehicle_vs_uav.png (2x2 chart)
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

PROJECT_DIR = Path(
    os.environ.get("WIC_PROJECT_DIR", str(Path(__file__).resolve().parent.parent))
)
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.uav_relay_env import (
    BaselineEmergencyEnv,
    EPISODE_STEPS,
    EmergencyWirelessCore,
    SLOT_DT_S,
    build_baseline_obs,
    decode_baseline_action,
)


def spawn_lena_server(lena_bin: Path, port: int, mimo: int, window_ms: int = 10) -> subprocess.Popen:
    """Spawn one C++ 5G-LENA Split-UE server instance and wait until UDP ready."""
    proc = subprocess.Popen(
        [
            str(lena_bin),
            f"--port={port}",
            f"--window-ms={window_ms}",
            "--numerology=0",
            "--fg-users=8",
            "--max-users=80",
            f"--mimo={mimo}",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        line = proc.stdout.readline() if proc.stdout else ""
        if not line or "Ready on UDP" in line:
            break
    return proc


def query_ns3(sock: socket.socket, port: int, payload: dict, step_id: int) -> dict:
    """Send one JSON state payload with explicit step_id and verify correlation."""
    payload["step_id"] = step_id
    sock.sendto(json.dumps(payload).encode("utf-8"), ("127.0.0.1", port))
    last_res = {}
    for _ in range(4):
        raw, _ = sock.recvfrom(65535)
        res = json.loads(raw.decode("utf-8"))
        last_res = res
        if "req_step_id" not in res or int(res["req_step_id"]) == step_id:
            return res
    return last_res


def run_episode(
    mode: str,
    num_users: int,
    demand_prob: float,
    seed: int,
    sock: socket.socket,
    port: int,
    model: PPO,
    vn: VecNormalize,
    det_channel: bool,
) -> Dict[str, object]:
    """Run one 200s episode on identical seed in either `vehicle_direct` or `uav_spor`."""
    core = EmergencyWirelessCore(
        num_users=num_users,
        demand_prob=demand_prob,
        randomize_start=False,
    )
    core.reset(seed=seed)

    sr_list: List[float] = []
    rate_list: List[float] = []
    snr_list: List[float] = []
    cqi_list: List[float] = []
    delay_list: List[float] = []
    dist_list: List[float] = []
    served_list: List[float] = []
    dem_list: List[float] = []
    urllc_list: List[float] = []
    embb_list: List[float] = []
    bh_snr_list: List[float] = []
    bh_cap_list: List[float] = []
    bh_conn_list: List[float] = []
    times_s: List[float] = []

    for slot in range(EPISODE_STEPS):
        if mode == "vehicle_direct":
            req = {
                "deterministic": det_channel,
                "direct_vehicle": True,
                "uav": [-150.0, -150.0, 1.7],
                "users": core.user_xy.ravel().tolist(),
                "demands": core.demands.tolist(),
            }
            res = query_ns3(sock, port, req, slot + 1)
            core.step_physics_and_ofdma(
                np.zeros(3, dtype=np.float64),
                np.ones(num_users, dtype=np.int32),
                np.ones(num_users, dtype=np.float64),
            )
        elif mode == "uav_spor":
            obs, active_idx = build_baseline_obs(
                core.uav_pos, core.user_xy, core.demands
            )
            norm_obs = vn.normalize_obs(obs[None, :])
            raw_act, _ = model.predict(norm_obs, deterministic=True)
            v_norm, assoc, bw = decode_baseline_action(
                raw_act[0], active_idx, num_users
            )
            req = {
                "deterministic": det_channel,
                "direct_vehicle": False,
                "uav": core.uav_pos.tolist(),
                "users": core.user_xy.ravel().tolist(),
                "demands": core.demands.tolist(),
                "assoc": assoc.tolist(),
                "bw": bw.tolist(),
            }
            res = query_ns3(sock, port, req, slot + 1)
            core.step_physics_and_ofdma(v_norm, assoc, bw)
        else:
            raise ValueError(f"Unsupported mode: {mode}")

        s = res["summary"]
        bh = res.get("backhaul", {})
        times_s.append(round((slot + 1) * SLOT_DT_S, 1))
        sr_list.append(float(s["service_ratio_pct"]))
        rate_list.append(float(s["total_rate_mbps"]))
        snr_list.append(float(s["avg_snr_db"]))
        cqi_list.append(float(s.get("avg_cqi", 0.0)))
        delay_list.append(float(s["avg_delay_ms"]))
        dist_list.append(float(s["avg_service_dist_m"]))
        served_list.append(float(s["served_count"]))
        dem_list.append(float(s["demanding_count"]))
        urllc_list.append(float(s.get("urllc_served", 0)))
        embb_list.append(float(s.get("embb_served", 0)))
        bh_snr_list.append(float(bh.get("snr_db", 0.0)))
        bh_cap_list.append(float(bh.get("capacity_mbps", 0.0)))
        bh_conn_list.append(1.0 if bh.get("status") == "CONNECTED" else 0.0)

    return {
        "service_ratio_pct": float(np.mean(sr_list)),
        "total_rate_mbps": float(np.mean(rate_list)),
        "avg_snr_db": float(np.mean(snr_list)),
        "avg_cqi": float(np.mean(cqi_list)),
        "avg_delay_ms": float(np.mean(delay_list)),
        "avg_service_dist_m": float(np.mean(dist_list)),
        "served_count": float(np.mean(served_list)),
        "demanding_count": float(np.mean(dem_list)),
        "urllc_served": float(np.mean(urllc_list)),
        "embb_served": float(np.mean(embb_list)),
        "bh_snr_db": float(np.mean(bh_snr_list)),
        "bh_cap_mbps": float(np.mean(bh_cap_list)),
        "bh_connected_pct": float(np.mean(bh_conn_list) * 100.0),
        "trace": {
            "times_s": times_s,
            "sr_pct": sr_list,
            "rate_mbps": rate_list,
            "bh_cap_mbps": bh_cap_list,
        },
    }


def aggregate_episodes(episodes: List[Dict[str, object]]) -> Dict[str, float]:
    """Compute mean and std across episodes for every scalar metric."""
    keys = [k for k in episodes[0].keys() if k != "trace"]
    out: Dict[str, float] = {}
    for k in keys:
        vals = np.array([float(ep[k]) for ep in episodes], dtype=np.float64)
        out[f"{k}_mean"] = round(float(np.mean(vals)), 3)
        out[f"{k}_std"] = round(float(np.std(vals)), 3)
    return out


def plot_comparison(
    user_counts: List[int],
    summary: Dict[str, Dict[str, dict]],
    traces: Dict[str, dict],
    out_path: Path,
):
    """Render a 2x2 publication-ready PNG comparing Vehicle Direct vs UAV-gNB (SPOR)."""
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 8.6))
    x = np.arange(len(user_counts))
    w = 0.34

    veh_color = "#f59e0b"
    uav_color = "#16a34a"
    bh_color = "#0284c7"

    veh_sr = [summary[str(j)]["vehicle_direct"]["service_ratio_pct_mean"] for j in user_counts]
    veh_sr_s = [summary[str(j)]["vehicle_direct"]["service_ratio_pct_std"] for j in user_counts]
    uav_sr = [summary[str(j)]["uav_spor"]["service_ratio_pct_mean"] for j in user_counts]
    uav_sr_s = [summary[str(j)]["uav_spor"]["service_ratio_pct_std"] for j in user_counts]

    ax = axes[0, 0]
    b1 = ax.bar(x - w / 2, veh_sr, w, yerr=veh_sr_s, capsize=3, color=veh_color, label="Xe Phát Trực Tiếp (25 m)")
    b2 = ax.bar(x + w / 2, uav_sr, w, yerr=uav_sr_s, capsize=3, color=uav_color, label="UAV-gNB + SPOR (50-100 m)")
    for rect in list(b1) + list(b2):
        h = rect.get_height()
        ax.text(rect.get_x() + rect.get_width() / 2.0, h + 1.5, f"{h:.1f}%", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax.set_title("(a) Tỷ Lệ Phục Vụ Khẩn Cấp $R_s$ (%)", fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels([f"J={j}" for j in user_counts])
    ax.set_ylabel("Service Ratio (%)")
    ax.set_ylim(0, max(uav_sr + veh_sr) * 1.25 + 5)
    ax.grid(axis="y", linestyle=":", alpha=0.5)
    ax.legend(fontsize=8.5)

    veh_dist = [summary[str(j)]["vehicle_direct"]["avg_service_dist_m_mean"] for j in user_counts]
    uav_dist = [summary[str(j)]["uav_spor"]["avg_service_dist_m_mean"] for j in user_counts]
    ax = axes[0, 1]
    b1 = ax.bar(x - w / 2, veh_dist, w, color=veh_color, label="Xe Phát Trực Tiếp")
    b2 = ax.bar(x + w / 2, uav_dist, w, color=uav_color, label="UAV-gNB + SPOR")
    for rect in list(b1) + list(b2):
        h = rect.get_height()
        ax.text(rect.get_x() + rect.get_width() / 2.0, h + 15, f"{h:.0f}m", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax.set_title("(b) Khoảng Cách Phục Vụ Trung Bình $\\bar{d}$ (m)", fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels([f"J={j}" for j in user_counts])
    ax.set_ylabel("Distance (m)")
    ax.set_ylim(0, max(veh_dist + uav_dist) * 1.18 + 50)
    ax.grid(axis="y", linestyle=":", alpha=0.5)
    ax.legend(fontsize=8.5)

    veh_rate = [summary[str(j)]["vehicle_direct"]["total_rate_mbps_mean"] for j in user_counts]
    uav_rate = [summary[str(j)]["uav_spor"]["total_rate_mbps_mean"] for j in user_counts]
    uav_bh = [summary[str(j)]["uav_spor"]["bh_cap_mbps_mean"] for j in user_counts]
    ax = axes[1, 0]
    bw3 = 0.25
    b1 = ax.bar(x - bw3, veh_rate, bw3, color=veh_color, label="Xe Trực Tiếp Access (Mbps)")
    b2 = ax.bar(x, uav_rate, bw3, color=uav_color, label="UAV-gNB Access (Mbps)")
    b3 = ax.bar(x + bw3, uav_bh, bw3, color=bh_color, label="UAV 5G IAB Backhaul (Mbps)")
    for rect in list(b1) + list(b2) + list(b3):
        h = rect.get_height()
        ax.text(rect.get_x() + rect.get_width() / 2.0, h + 6, f"{h:.0f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold")
    ax.set_title("(c) Thông Lượng 5G NR Access & 5G IAB Backhaul", fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels([f"J={j}" for j in user_counts])
    ax.set_ylabel("Data Rate / Capacity (Mbps)")
    ax.set_ylim(0, max(uav_bh + uav_rate + veh_rate) * 1.18 + 20)
    ax.grid(axis="y", linestyle=":", alpha=0.5)
    ax.legend(fontsize=8)

    ax = axes[1, 1]
    t = traces["vehicle_direct"]["times_s"]
    ax.plot(t, traces["vehicle_direct"]["sr_pct"], "--", lw=1.8, color=veh_color, label="Xe Phát Trực Tiếp (25 m)")
    ax.plot(t, traces["uav_spor"]["sr_pct"], "-", lw=2.0, color=uav_color, label="UAV-gNB + SPOR")
    ax.set_title(f"(d) Diễn Biến Tỷ Lệ Phục Vụ 200s (J={user_counts[0]}, cùng Seed)", fontweight="bold")
    ax.set_xlabel("Thời gian nhiệm vụ t (s)")
    ax.set_ylabel("Service Ratio (%)")
    ax.set_xlim(0, 200)
    ax.set_ylim(0, 105)
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.legend(fontsize=8.5)

    fig.suptitle(
        "So Sánh Trực Tiếp: Trạm Xe Quân Sự (25 m) vs. UAV-gNB + SPOR (5G-LENA nr v5.3 Split-UE · UMa)",
        fontsize=12.5,
        fontweight="bold",
    )
    fig.tight_layout()
    fig.savefig(str(out_path), dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description="Compare Direct Military Vehicle 5G vs. UAV-gNB + SPOR via C++ NS-3 server"
    )
    parser.add_argument("--episodes", type=int, default=10, help="Episodes per user density")
    parser.add_argument("--users", type=str, default="30,60,80", help="Comma-separated user counts J")
    parser.add_argument("--demand-prob", type=float, default=0.5, help="Poisson demand probability P_i")
    parser.add_argument("--seed", type=int, default=2026, help="Base random seed")
    parser.add_argument("--port", type=int, default=19988, help="Base UDP port (uses port for UAV, port+1 for VEH)")
    parser.add_argument("--mimo", type=int, default=1, choices=[0, 1], help="Enable Massive MIMO 64x4 + Beamforming (0=SISO, 1=MIMO)")
    parser.add_argument(
        "--deterministic-channel",
        action="store_true",
        help="Disable stochastic log-normal shadowing in NS-3",
    )
    parser.add_argument(
        "--out-dir",
        type=str,
        default=str(PROJECT_DIR / "comparison_results"),
        help="Output directory for CSV, JSON, and PNG plots",
    )
    args = parser.parse_args()

    user_counts = [int(x.strip()) for x in args.users.split(",") if x.strip()]
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    models_dir = PROJECT_DIR / "ppo" / "models"
    vn = VecNormalize.load(
        str(models_dir / "vecnorm_spor.pkl"),
        DummyVecEnv([lambda: BaselineEmergencyEnv()]),
    )
    vn.training = False
    vn.norm_reward = False
    model = PPO.load(str(models_dir / "spor_uav.zip"), env=vn, device="cpu")

    lena_bin = PROJECT_DIR / "ns3_sim" / "uav_iot_5glena_server"
    uav_port = args.port
    veh_port = args.port + 1
    proc_uav = spawn_lena_server(lena_bin, uav_port, args.mimo, window_ms=10)
    proc_veh = spawn_lena_server(lena_bin, veh_port, args.mimo, window_ms=10)
    sock_uav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_uav.settimeout(5.0)
    sock_veh = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_veh.settimeout(5.0)

    summary: Dict[str, Dict[str, dict]] = {}
    rep_traces: Dict[str, dict] = {}
    t0 = time.monotonic()

    try:
        print(
            f"\n=== SO SANH XE PHAT TRUC TIEP vs UAV-gNB + SPOR "
            f"(5G-LENA Split-UE · 2 Parallel NS-3 Workers · MIMO={args.mimo}) "
            f"(episodes={args.episodes}, P_i={args.demand_prob}, users={user_counts}) ==="
        )
        with ThreadPoolExecutor(max_workers=2) as pool:
            for j_idx, j_cnt in enumerate(user_counts):
                veh_eps: List[Dict[str, object]] = []
                uav_eps: List[Dict[str, object]] = []
                for ep in range(args.episodes):
                    ep_seed = args.seed + j_cnt * 100 + ep
                    fut_v = pool.submit(
                        run_episode,
                        "vehicle_direct",
                        j_cnt,
                        args.demand_prob,
                        ep_seed,
                        sock_veh,
                        veh_port,
                        model,
                        vn,
                        args.deterministic_channel,
                    )
                    fut_u = pool.submit(
                        run_episode,
                        "uav_spor",
                        j_cnt,
                        args.demand_prob,
                        ep_seed,
                        sock_uav,
                        uav_port,
                        model,
                        vn,
                        args.deterministic_channel,
                    )
                    ep_v = fut_v.result()
                    ep_u = fut_u.result()
                    veh_eps.append(ep_v)
                    uav_eps.append(ep_u)
                    if j_idx == 0 and ep == 0:
                        rep_traces["vehicle_direct"] = ep_v["trace"]
                        rep_traces["uav_spor"] = ep_u["trace"]

                veh_agg = aggregate_episodes(veh_eps)
                uav_agg = aggregate_episodes(uav_eps)
                gain_sr = uav_agg["service_ratio_pct_mean"] - veh_agg["service_ratio_pct_mean"]
                mult_sr = uav_agg["service_ratio_pct_mean"] / max(1e-6, veh_agg["service_ratio_pct_mean"])
                summary[str(j_cnt)] = {
                    "vehicle_direct": veh_agg,
                    "uav_spor": uav_agg,
                    "uav_gain_service_ratio_pct_pts": round(gain_sr, 2),
                    "uav_service_ratio_multiplier": round(mult_sr, 2),
                }

                print(
                    f"\n[J={j_cnt:2d} Users]"
                    f"\n  Xe Truc Tiep (25m) : Rs={veh_agg['service_ratio_pct_mean']:5.2f}±{veh_agg['service_ratio_pct_std']:4.2f}% "
                    f"| Served={veh_agg['served_count_mean']:4.1f}/{veh_agg['demanding_count_mean']:4.1f} "
                    f"| Rate={veh_agg['total_rate_mbps_mean']:6.2f} Mbps "
                    f"| Dist={veh_agg['avg_service_dist_m_mean']:6.1f} m "
                    f"| SNR={veh_agg['avg_snr_db_mean']:5.1f} dB (CQI {veh_agg['avg_cqi_mean']:4.1f})"
                    f"\n  UAV-gNB + SPOR     : Rs={uav_agg['service_ratio_pct_mean']:5.2f}±{uav_agg['service_ratio_pct_std']:4.2f}% "
                    f"| Served={uav_agg['served_count_mean']:4.1f}/{uav_agg['demanding_count_mean']:4.1f} "
                    f"| Rate={uav_agg['total_rate_mbps_mean']:6.2f} Mbps "
                    f"| Dist={uav_agg['avg_service_dist_m_mean']:6.1f} m "
                    f"| SNR={uav_agg['avg_snr_db_mean']:5.1f} dB (CQI {uav_agg['avg_cqi_mean']:4.1f}) "
                    f"| IAB={uav_agg['bh_cap_mbps_mean']:5.1f} Mbps ({uav_agg['bh_snr_db_mean']:4.1f} dB)"
                    f"\n  -> Chenh lech UAV vs Xe: +{gain_sr:.2f} diem % (gap {mult_sr:.2f}x so user duoc phuc vu)"
                )
    finally:
        sock_uav.close()
        sock_veh.close()
        for p in (proc_uav, proc_veh):
            p.terminate()
            try:
                p.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                p.kill()
        vn.close()

    csv_path = out_dir / "comparison_summary.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow([
            "Num_Users_J",
            "Mode",
            "Service_Ratio_Mean_Pct",
            "Service_Ratio_Std_Pct",
            "Served_Users_Mean",
            "Demanding_Users_Mean",
            "Sum_Rate_Mbps_Mean",
            "Avg_Dist_m_Mean",
            "Avg_SNR_dB_Mean",
            "Avg_CQI_Mean",
            "Avg_Delay_ms_Mean",
            "Backhaul_Cap_Mbps_Mean",
            "Backhaul_SNR_dB_Mean",
        ])
        for j_cnt in user_counts:
            for mode in ("vehicle_direct", "uav_spor"):
                m = summary[str(j_cnt)][mode]
                w.writerow([
                    j_cnt,
                    mode,
                    m["service_ratio_pct_mean"],
                    m["service_ratio_pct_std"],
                    m["served_count_mean"],
                    m["demanding_count_mean"],
                    m["total_rate_mbps_mean"],
                    m["avg_service_dist_m_mean"],
                    m["avg_snr_db_mean"],
                    m["avg_cqi_mean"],
                    m["avg_delay_ms_mean"],
                    m["bh_cap_mbps_mean"],
                    m["bh_snr_db_mean"],
                ])

    json_payload = {
        "config": {
            "episodes_per_user_count": args.episodes,
            "user_counts": user_counts,
            "demand_prob": args.demand_prob,
            "seed_base": args.seed,
            "deterministic_channel": args.deterministic_channel,
            "parallel_shadow_workers": 2,
            "mimo_enabled": bool(args.mimo),
            "elapsed_s": round(time.monotonic() - t0, 2),
        },
        "results": summary,
    }
    json_path = out_dir / "comparison_summary.json"
    json_path.write_text(json.dumps(json_payload, indent=2), encoding="utf-8")

    png_path = out_dir / "comparison_vehicle_vs_uav.png"
    plot_comparison(user_counts, summary, rep_traces, png_path)

    print(f"\n[OK] Saved outputs in {round(time.monotonic() - t0, 1)}s:")
    print(f"  - CSV  : {csv_path}")
    print(f"  - JSON : {json_path}")
    print(f"  - Plot : {png_path}\n")


if __name__ == "__main__":
    main()
