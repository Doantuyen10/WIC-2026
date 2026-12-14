#!/usr/bin/env python3
"""
Benchmark & Bottleneck Profiler:
Compares Monolithic Full-Stack 5G-LENA (all N UEs in MAC/PHY/EPC) vs.
Multi-Fidelity Split-UE 5G-LENA (K=8 full-stack focal UEs + N-K aggregated background UEs
injecting native RBG bitmask occupancy + Interference-over-Thermal noise rise).
"""

import json
import os
import socket
import subprocess
import time
from pathlib import Path

import numpy as np

PROJECT_DIR = Path(os.environ.get("WIC_PROJECT_DIR", str(Path(__file__).resolve().parent.parent)))
LENA_BIN = PROJECT_DIR / "ns3_sim" / "uav_iot_5glena_server"
OUT_JSON = PROJECT_DIR / "comparison_results" / "split_ue_benchmark.json"


def start_server(port: int, fg_users: int, max_users: int, window_ms: int = 20):
    t0 = time.perf_counter()
    proc = subprocess.Popen(
        [
            str(LENA_BIN),
            f"--port={port}",
            f"--fg-users={fg_users}",
            f"--max-users={max_users}",
            f"--window-ms={window_ms}",
            "--numerology=0",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    while True:
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError(f"5G-LENA exited early: {proc.stderr.read()}")
        if "Ready on UDP" in line:
            warmup_s = time.perf_counter() - t0
            return proc, warmup_s


def run_profile(mode_name: str, fg_users: int, total_users: int, pi: float, direct: bool, steps: int = 12, port: int = 19985):
    proc, warmup_s = start_server(port=port, fg_users=fg_users, max_users=max(fg_users, total_users))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(15.0)
    rng = np.random.default_rng(2026)

    compute_list = []
    sim_list = []
    bg_us_list = []
    rs_list = []
    rate_list = []
    delay_list = []
    pdr_list = []
    snr_list = []
    rbg_occ_list = []
    rbg_total = 106
    iot_list = []

    try:
        u_xy = rng.uniform(350.0, 1650.0, size=(total_users, 2))
        dems = (rng.random(total_users) < pi).astype(int).tolist()
        # 2 settle steps + N measured steps
        for step in range(steps + 2):
            # Mild random mobility perturbation
            u_xy = np.clip(u_xy + rng.normal(0.0, 2.0, size=u_xy.shape), 250.0, 1750.0)
            req = {
                "uav": [1000.0 + 4.0 * step, 1000.0, 75.0],
                "users": u_xy.ravel().tolist(),
                "demands": dems,
                "direct_vehicle": direct,
            }
            sock.sendto(json.dumps(req).encode("utf-8"), ("127.0.0.1", port))
            res = json.loads(sock.recvfrom(65535)[0].decode("utf-8"))
            if step < 2:
                continue
            s = res["summary"]
            sp = res.get("split_ue", {})
            compute_list.append(float(res["compute_ms"]))
            sim_list.append(float(sp.get("sim_run_ms", res["compute_ms"])))
            bg_us_list.append(float(sp.get("bg_model_us", 0.0)))
            rs_list.append(float(s["service_ratio_pct"]))
            rate_list.append(float(s["total_rate_mbps"]))
            delay_list.append(float(s["avg_delay_ms"]))
            pdr_list.append(float(s["pdr_pct"]))
            snr_list.append(float(s["avg_snr_db"]))
            rbg_occ_list.append(float(sp.get("rbg_occupied_bg", 0)))
            rbg_total = int(sp.get("rbg_total", 106))
            iot_list.append(float(sp.get("bg_iot_db", 0.0)))
    finally:
        sock.close()
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()

    mean_comp = float(np.mean(compute_list))
    return {
        "name": mode_name,
        "fg_users": fg_users,
        "total_users": total_users,
        "demand_prob": pi,
        "direct_vehicle": direct,
        "warmup_s": round(warmup_s, 3),
        "compute_ms_mean": round(mean_comp, 2),
        "compute_ms_p95": round(float(np.percentile(compute_list, 95)), 2),
        "sim_run_ms_mean": round(float(np.mean(sim_list)), 2),
        "bg_model_us_mean": round(float(np.mean(bg_us_list)), 1),
        "max_hz": round(1000.0 / max(1e-3, mean_comp), 1),
        "realtime_factor_vs_20ms": round(20.0 / max(1e-3, mean_comp), 2),
        "service_ratio_pct_mean": round(float(np.mean(rs_list)), 1),
        "rate_mbps_mean": round(float(np.mean(rate_list)), 2),
        "delay_ms_mean": round(float(np.mean(delay_list)), 2),
        "pdr_pct_mean": round(float(np.mean(pdr_list)), 1),
        "snr_db_mean": round(float(np.mean(snr_list)), 1),
        "rbg_occ_mean": round(float(np.mean(rbg_occ_list)), 1),
        "rbg_total": rbg_total,
        "bg_iot_db_mean": round(float(np.mean(iot_list)), 2),
    }


def main():
    assert LENA_BIN.is_file(), f"Missing {LENA_BIN}"
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)

    cases = [
        ("Monolithic J=30 (UAV)",      30, 30, 0.5, False, 8),
        ("Split-UE   J=30 (UAV)",       8, 30, 0.5, False, 12),
        ("Monolithic J=60 (UAV)",      60, 60, 0.5, False, 8),
        ("Split-UE   J=60 (UAV)",       8, 60, 0.5, False, 12),
        ("Monolithic J=80 (UAV)",      80, 80, 0.5, False, 6),
        ("Split-UE   J=80 (UAV)",       8, 80, 0.5, False, 12),
        ("Split-UE   J=80 (Pi=0.2)",    8, 80, 0.2, False, 12),
        ("Split-UE   J=80 (Vehicle)",   8, 80, 0.5, True,  12),
    ]

    results = []
    print("=== 5G-LENA Monolithic vs. Multi-Fidelity Split-UE Benchmark (20ms window, mu=0) ===")
    for name, fg, tot, pi, direct, steps in cases:
        r = run_profile(name, fg, tot, pi, direct, steps=steps)
        results.append(r)
        print(
            f"{r['name']:26s} | warm={r['warmup_s']:4.2f}s | step={r['compute_ms_mean']:6.1f}ms "
            f"(p95={r['compute_ms_p95']:6.1f}ms, bg={r['bg_model_us_mean']:5.1f}us) | "
            f"{r['max_hz']:5.1f} Hz | RBG={r['rbg_occ_mean']:4.1f}/{r['rbg_total']} "
            f"IoT=+{r['bg_iot_db_mean']:4.2f}dB | R_s={r['service_ratio_pct_mean']:5.1f}% "
            f"Rate={r['rate_mbps_mean']:5.2f}Mbps Delay={r['delay_ms_mean']:5.2f}ms PDR={r['pdr_pct_mean']:5.1f}%"
        )

    # Compute pair speedups
    speedups = {}
    by_name = {r["name"]: r for r in results}
    for j in (30, 60, 80):
        m = by_name[f"Monolithic J={j} (UAV)"]
        s = by_name[f"Split-UE   J={j} (UAV)"]
        spd = round(m["compute_ms_mean"] / max(1e-3, s["compute_ms_mean"]), 2)
        warm_spd = round(m["warmup_s"] / max(1e-3, s["warmup_s"]), 2)
        speedups[f"J={j}"] = {"step_speedup_x": spd, "warmup_speedup_x": warm_spd}
        print(f"  -> Speedup at J={j}: {spd}x faster per step ({m['compute_ms_mean']}ms -> {s['compute_ms_mean']}ms), {warm_spd}x faster warmup")

    payload = {"results": results, "speedups": speedups}
    OUT_JSON.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"Saved benchmark report to {OUT_JSON}")


if __name__ == "__main__":
    main()
