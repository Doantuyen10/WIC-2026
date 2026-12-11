#!/usr/bin/env python3
"""
Export training convergence curves (Figs. 4-7) and evaluation benchmarks (Figs. 8-9)
into clean Excel-ready CSV files under `ppo/results/csv_exports/`.
"""

import csv
import json
from pathlib import Path

PROJECT_DIR = Path("/home/doantuyen/WIC-2026")
RESULTS_DIR = PROJECT_DIR / "ppo" / "results"
OUT_DIR = RESULTS_DIR / "csv_exports"
ALGOS = ("spor", "ppo", "ddpg", "fp")


def write_csv(path: Path, headers: list, rows: list):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(headers)
        w.writerows(rows)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    hist = json.loads((RESULTS_DIR / "training_histories.json").read_text(encoding="utf-8"))
    eval_data = json.loads((RESULTS_DIR / "evaluation.json").read_text(encoding="utf-8"))

    # Align by episode grid from SPOR
    base_rows = hist["spor"]
    by_algo_ep = {
        a: {r["episode"]: r for r in hist.get(a, [])}
        for a in ALGOS
    }

    # 1. Wide-format CSVs matching Figures 4, 5, 6, 7 of baseline paper
    fig_specs = [
        ("fig4_reward_convergence.csv", "mean_step_reward"),
        ("fig6_service_ratio_convergence.csv", "service_ratio"),
        ("fig7_service_dist_convergence.csv", "avg_service_dist_m"),
    ]
    for fname, metric in fig_specs:
        rows = []
        for r0 in base_rows:
            ep, st = r0["episode"], r0["steps"]
            rows.append([ep, st] + [by_algo_ep[a].get(ep, {}).get(metric, "") for a in ALGOS])
        write_csv(OUT_DIR / fname, ["Episode", "Steps", "SPOR", "PPO", "DDPG", "FP"], rows)

    # Fig 5: both normalized DTR and Mbps
    rows_f5 = []
    for r0 in base_rows:
        ep, st = r0["episode"], r0["steps"]
        dtrs = [by_algo_ep[a].get(ep, {}).get("norm_dtr", "") for a in ALGOS]
        mbps = [by_algo_ep[a].get(ep, {}).get("sum_rate_mbps", "") for a in ALGOS]
        rows_f5.append([ep, st] + dtrs + mbps)
    write_csv(
        OUT_DIR / "fig5_dtr_convergence.csv",
        [
            "Episode", "Steps",
            "SPOR_r_dtr", "PPO_r_dtr", "DDPG_r_dtr", "FP_r_dtr",
            "SPOR_Mbps", "PPO_Mbps", "DDPG_Mbps", "FP_Mbps",
        ],
        rows_f5,
    )

    # 2. Full long-format training history
    long_rows = []
    for a in ALGOS:
        for r in hist.get(a, []):
            long_rows.append([
                a.upper(),
                r.get("episode", ""),
                r.get("steps", ""),
                r.get("elapsed_s", ""),
                r.get("mean_step_reward", ""),
                r.get("episode_return", ""),
                r.get("norm_dtr", ""),
                r.get("sum_rate_mbps", ""),
                r.get("service_ratio", ""),
                r.get("avg_service_dist_m", ""),
                r.get("ee_mbit_per_j", ""),
            ])
    write_csv(
        OUT_DIR / "all_training_histories_long.csv",
        [
            "Algorithm", "Episode", "Steps", "Elapsed_s",
            "Mean_Step_Reward", "Episode_Return", "Norm_DTR",
            "Sum_Rate_Mbps", "Service_Ratio", "Avg_Service_Dist_m", "EE_Mbit_per_J",
        ],
        long_rows,
    )

    # 3. Fig 8: Scalability by user count J in {20, 30, 40, 60, 80}
    scale_map = dict(eval_data["scalability_by_user_count"])
    scale_map["30"] = eval_data["heldout_30ep_j30_pi05"]
    rows_f8 = []
    for j_str in ("20", "30", "40", "60", "80"):
        sr_vals = [scale_map[j_str][a]["service_ratio"] for a in ALGOS]
        mbps_vals = [scale_map[j_str][a]["sum_rate_mbps"] for a in ALGOS]
        rows_f8.append([int(j_str)] + sr_vals + mbps_vals)
    write_csv(
        OUT_DIR / "fig8_scalability_users.csv",
        [
            "Num_Users_J",
            "SPOR_ServiceRatio", "PPO_ServiceRatio", "DDPG_ServiceRatio", "FP_ServiceRatio",
            "SPOR_Mbps", "PPO_Mbps", "DDPG_Mbps", "FP_Mbps",
        ],
        rows_f8,
    )

    # 4. Fig 9: Robustness by demand probability P_i in {0.2, 0.4, 0.5, 0.6, 0.8}
    dem_map = dict(eval_data["robustness_by_demand_prob"])
    dem_map["0.5"] = eval_data["heldout_30ep_j30_pi05"]
    rows_f9 = []
    for p_str in ("0.2", "0.4", "0.5", "0.6", "0.8"):
        sr_vals = [dem_map[p_str][a]["service_ratio"] for a in ALGOS]
        mbps_vals = [dem_map[p_str][a]["sum_rate_mbps"] for a in ALGOS]
        rows_f9.append([float(p_str)] + sr_vals + mbps_vals)
    write_csv(
        OUT_DIR / "fig9_demand_prob.csv",
        [
            "Demand_Prob_Pi",
            "SPOR_ServiceRatio", "PPO_ServiceRatio", "DDPG_ServiceRatio", "FP_ServiceRatio",
            "SPOR_Mbps", "PPO_Mbps", "DDPG_Mbps", "FP_Mbps",
        ],
        rows_f9,
    )

    # 5. Export paper_metrics.json tables (30-seed mean±std, ablation, NS-3 closed-loop) if present
    pm_path = PROJECT_DIR / "conference_paper" / "paper_metrics.json"
    if pm_path.is_file():
        pm = json.loads(pm_path.read_text(encoding="utf-8"))
        b30 = pm.get("benchmark_30seeds", {})
        if b30:
            rows_b = []
            for a in ALGOS:
                r = b30.get(a, {})
                rows_b.append([
                    a.upper(),
                    r.get("rew_mean", ""), r.get("rew_std", ""),
                    r.get("dtr_mean", ""), r.get("dtr_std", ""),
                    r.get("mbps_mean", ""), r.get("mbps_std", ""),
                    r.get("ser_pct_mean", ""), r.get("ser_pct_std", ""),
                    r.get("dist_mean", ""), r.get("dist_std", ""),
                    r.get("ee_mean", ""), r.get("ee_std", ""),
                ])
            write_csv(
                OUT_DIR / "table_benchmark_30seeds.csv",
                [
                    "Algorithm", "Reward_Mean", "Reward_Std", "NormDTR_Mean", "NormDTR_Std",
                    "Mbps_Mean", "Mbps_Std", "ServiceRatioPct_Mean", "ServiceRatioPct_Std",
                    "AvgDistM_Mean", "AvgDistM_Std", "EE_MbitPerJ_Mean", "EE_MbitPerJ_Std",
                ],
                rows_b,
            )

        abl = pm.get("ablation_30seeds", {})
        if abl:
            rows_a = []
            for k, r in abl.items():
                rows_a.append([
                    k, r.get("rew_mean", ""), r.get("mbps_mean", ""),
                    r.get("ser_pct_mean", ""), r.get("dist_mean", ""), r.get("ee_mean", ""),
                ])
            write_csv(
                OUT_DIR / "table_ablation_study.csv",
                ["Variant", "Reward_Mean", "Mbps_Mean", "ServiceRatioPct_Mean", "AvgDistM_Mean", "EE_MbitPerJ_Mean"],
                rows_a,
            )

        cosim = pm.get("cosim_and_latency", {})
        cs_sum = cosim.get("summary", {})
        cpu_lat = cosim.get("cpu_inference_ms", {})
        if cs_sum:
            rows_c = []
            for k, r in cs_sum.items():
                rows_c.append([
                    k.upper(),
                    r.get("mean_rate_mbps", ""), r.get("steady_rate_mbps", ""),
                    r.get("mean_ser_pct", ""), r.get("steady_ser_pct", ""),
                    r.get("mean_delay_ms", ""), r.get("rms_track_lag_m", ""),
                    cpu_lat.get(k, {}).get("median_ms", ""),
                ])
            write_csv(
                OUT_DIR / "table_ns3_cosim_200s.csv",
                [
                    "Algorithm", "FullEp_Mbps", "Steady_Mbps",
                    "FullEp_ServiceRatioPct", "Steady_ServiceRatioPct",
                    "Steady_Delay_ms", "RMS_Track_Lag_m", "CPU_Inference_Median_ms",
                ],
                rows_c,
            )

    print(f"Exported CSV files to {OUT_DIR}")


if __name__ == "__main__":
    main()
