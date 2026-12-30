#!/usr/bin/env python3
"""
End-to-End Integration Verification for UAV 5G-LENA NR Emergency System:
  1. Validates XML structure of Gazebo SDF world & 3D post-disaster urban map + PBR textures
  2. Verifies SHA-256 integrity & loading of the SPOR SB3 model in PPOFleetBridge
  3. Spawns the compiled C++ 5G-LENA Split-UE server (`uav_iot_5glena_server`) and verifies
     live closed-loop JSON co-simulation for `spor` and `vehicle_direct` at J = 60 UEs.
"""

import json
from concurrent.futures import ThreadPoolExecutor
import os
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

PROJECT_DIR = Path(os.environ.get("WIC_PROJECT_DIR", str(Path(__file__).resolve().parent.parent)))
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.ppo_bridge import PPOFleetBridge


def _spawn_lena(lena_bin: Path, port: int) -> subprocess.Popen:
    proc = subprocess.Popen(
        [str(lena_bin), f"--port={port}", "--window-ms=20", "--numerology=0", "--fg-users=8", "--max-users=80"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    deadline = time.time() + 15.0
    while time.time() < deadline:
        line = proc.stdout.readline() if proc.stdout else ""
        if not line or "Ready on UDP" in line:
            break
    return proc


def _rpc_json(sock: socket.socket, port: int, payload: dict, step_id: int) -> dict:
    payload = dict(payload)
    payload["step_id"] = step_id
    sock.sendto(json.dumps(payload).encode("utf-8"), ("127.0.0.1", port))
    res = json.loads(sock.recvfrom(65535)[0].decode("utf-8"))
    assert int(res.get("req_step_id", -1)) == step_id, f"step_id mismatch: expected {step_id}, got {res.get('req_step_id')}"
    return res


def main():
    print("[1/3] Checking Gazebo 3D Disaster World SDF & Satellite Textures...")
    for sdf_rel in ("worlds/uav_iot_relay_world.sdf", "models/realistic_valley/model.sdf"):
        p = PROJECT_DIR / sdf_rel
        assert p.is_file(), f"Missing {p}"
        ET.parse(str(p))
    for img_rel in (
        "models/realistic_valley/textures/valley_aerial.png",
        "web_dashboard/valley_aerial.png",
        "ppo/results/convergence_curves.png",
        "ppo/results/scalability_and_demand.png",
        "ppo/results/ppo_trajectories.png",
    ):
        p = PROJECT_DIR / img_rel
        assert p.is_file() and p.stat().st_size > 1024, f"Missing or empty asset: {p}"
    print("  -> SDF XML & visual/plot assets OK!")

    print("[2/3] Loading PPOFleetBridge & Verifying SHA-256 Contract for SPOR...")
    bridge = PPOFleetBridge(PROJECT_DIR / "ppo", verify_hashes=True)
    assert bridge.hashes_verified, "SHA-256 verification failed"
    print(f"  -> Loaded models: {list(bridge.models.keys())} (SHA-256 verified!)")

    print("[3/3] Testing Live Closed-Loop Co-Simulation + Sticky FG + 2 Parallel Shadow Workers...")
    lena_bin = PROJECT_DIR / "ns3_sim" / "uav_iot_5glena_server"
    assert lena_bin.is_file(), f"Missing {lena_bin} (run scripts/build_5glena_server.sh)"
    test_port = 19998
    shadow_port = test_port + 1
    proc = _spawn_lena(lena_bin, test_port)
    proc_shadow = _spawn_lena(lena_bin, shadow_port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(10.0)
    sock_shadow = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_shadow.settimeout(10.0)
    try:
        rng = np.random.default_rng(123)
        users_xy = rng.uniform(400.0, 4600.0, size=(60, 2))
        demands = (rng.random(60) < 0.5).astype(int).tolist()
        iot_telemetry = {
            "users": [
                {"id": f"user_{i+1:02d}", "idx": i, "x": float(users_xy[i, 0]), "y": float(users_xy[i, 1]), "demand": demands[i]}
                for i in range(60)
            ]
        }
        uav_poses = {"uav_1": {"x": 0.0, "y": 0.0, "z": 15.0, "vx": 0.0, "vy": 0.0, "vz": 0.0, "motors_enabled": True}}

        step_id = 1
        req0 = {
            "uav": [2500.0, 2500.0, 75.0],
            "users": users_xy.ravel().tolist(),
            "demands": demands,
        }
        ns3_state = _rpc_json(sock, test_port, req0, step_id)

        bridge.set_algorithm("spor")
        res = None
        targets = None
        for idx_step in range(3):
            step_id += 1
            targets, alloc, _ = bridge.step_closed_loop(uav_poses, iot_telemetry, ns3_state)
            req = {
                "uav": [2500.0, 2500.0, 75.0],
                "users": users_xy.ravel().tolist(),
                "demands": demands,
                "assoc": alloc["assoc"],
                "bw": alloc["bw"],
            }
            res = _rpc_json(sock, test_port, req, step_id)
            ns3_state = res
            sp_chk = res["split_ue"]
            if idx_step >= 1:
                assert sp_chk["fg_reassign_count"] == 0, f"Expected 0 reassignments on sticky step {step_id}, got {sp_chk}"
                assert sp_chk["fg_sticky_count"] >= sp_chk["fg_demanding"] - 1, f"Expected high sticky retention on step {step_id}, got {sp_chk}"

        s = res["summary"]
        sp = res["split_ue"]
        mm = res.get("mimo", {})
        assert len(res["users"]) == 60, f"Expected 60 users, got {len(res['users'])}"
        assert sp["mode"] == "MULTI_FIDELITY_SPLIT_UE", f"Unexpected mode: {sp}"
        assert sp["rbg_occupied_bg"] > 0, f"Expected background RBG occupancy > 0: {sp}"
        assert sp["fg_measured_snr_count"] > 0, f"Expected fg_measured_snr_count > 0: {sp}"
        valid_sources = ("5G_LENA_MEASURED", "5G_LENA_WARMUP", "BG_ANALYTICAL")
        for u in res["users"]:
            assert u.get("metric_source") in valid_sources, f"Invalid metric_source: {u}"
            assert "fg_slot" in u, f"Missing fg_slot: {u}"
        assert mm.get("enabled") is True, f"Expected Massive MIMO enabled: {mm}"
        assert mm.get("gnb_elements", 0) == 16, f"Expected gNB elements == 16 (2x4x2): {mm}"
        assert mm.get("avg_rank", 0.0) >= 1.0, f"Expected avg_rank >= 1.0: {mm}"
        assert s["rx_packets"] > 0 and s["total_rate_mbps"] > 0.0, f"Unexpected summary: {s}"
        assert res["compute_ms"] < 250.0, f"Expected real-time compute_ms < 250ms, got {res['compute_ms']}"

        # Verify explicit demand flip (1 -> 0) triggers clean slot reassignment
        fg_active_user = next(u for u in res["users"] if u["fidelity"] == "FG" and u["demand"] == 1)
        flipped_demands = list(demands)
        flipped_demands[int(fg_active_user["idx"])] = 0
        step_id += 1
        res_flip = _rpc_json(
            sock,
            test_port,
            {
                "uav": [2500.0, 2500.0, 75.0],
                "users": users_xy.ravel().tolist(),
                "demands": flipped_demands,
            },
            step_id,
        )
        assert res_flip["split_ue"]["fg_reassign_count"] >= 1, (
            f"Expected fg_reassign_count >= 1 after flipping FG user demand, got {res_flip['split_ue']}"
        )

        # Verify distance-hysteresis handover when UAV relocates far away
        step_id += 1
        res_move = _rpc_json(
            sock,
            test_port,
            {
                "uav": [4600.0, 4600.0, 75.0],
                "users": users_xy.ravel().tolist(),
                "demands": demands,
            },
            step_id,
        )
        assert res_move["split_ue"]["fg_reassign_count"] >= 1, (
            f"Expected fg_reassign_count >= 1 after UAV relocation to (4600,4600), got {res_move['split_ue']}"
        )

        # Verify 2 parallel NS-3 workers (SPOR on test_port vs VEH on shadow_port)
        step_id += 1
        req_spor_par = {
            "uav": [2500.0, 2500.0, 75.0],
            "users": users_xy.ravel().tolist(),
            "demands": demands,
        }
        req_veh_par = {
            "direct_vehicle": True,
            "uav": [-150.0, -150.0, 1.7],
            "users": users_xy.ravel().tolist(),
            "demands": demands,
        }
        # Verify outside-map coordinates are preserved (not clamped to 0)
        step_id += 1
        res_out = _rpc_json(
            sock,
            test_port,
            {
                "uav": [-150.0, -150.0, 75.0],
                "users": users_xy.ravel().tolist(),
                "demands": demands,
            },
            step_id,
        )
        assert abs(res_out["uav"]["x"] - (-150.0)) < 1e-2 and abs(res_out["uav"]["y"] - (-150.0)) < 1e-2, (
            f"Expected outside UAV (-150,-150) preserved, got {res_out['uav']}"
        )
        assert abs(res_out["backhaul"]["vehicle_x"] - (-400.0)) < 1e-2 and abs(res_out["backhaul"]["vehicle_y"] - (-400.0)) < 1e-2, (
            f"Expected vehicle (-400,-400), got {res_out['backhaul']}"
        )
        step_id += 1
        t_par0 = time.perf_counter()
        with ThreadPoolExecutor(max_workers=2) as pool:
            f_u = pool.submit(_rpc_json, sock, test_port, req_spor_par, step_id)
            f_v = pool.submit(_rpc_json, sock_shadow, shadow_port, req_veh_par, step_id)
            res_u_par = f_u.result()
            res_veh = f_v.result()
        par_wall_ms = (time.perf_counter() - t_par0) * 1000.0
        assert res_veh["backhaul"]["status"] == "DIRECT_TX"
        assert par_wall_ms < 250.0, f"Expected parallel shadow wall-clock < 250ms, got {par_wall_ms:.1f}ms"
        sp_u = res_u_par["split_ue"]
        sp_v = res_veh["split_ue"]
        assert sp_u.get("channel_model") == "3GPP-TR36.777-UMa-AV", f"Unexpected UAV channel model: {sp_u}"
        assert sp_v.get("channel_model") == "3GPP-TR38.901-UMa-Terrestrial", f"Unexpected VEH channel model: {sp_v}"
        assert sp_u.get("avg_los_prob_pct", 0.0) > sp_v.get("avg_los_prob_pct", 0.0) + 40.0, (
            f"Expected UAV LoS prob > VEH LoS prob + 40%: UAV={sp_u.get('avg_los_prob_pct')} VEH={sp_v.get('avg_los_prob_pct')}"
        )
        assert sp_u.get("coverage_radius_m", 0.0) > sp_v.get("coverage_radius_m", 0.0) * 1.8, (
            f"Expected UAV coverage_radius_m > 1.8x VEH: UAV={sp_u.get('coverage_radius_m')} VEH={sp_v.get('coverage_radius_m')}"
        )

        sv = res_veh["summary"]
        su = res_u_par["summary"]
        assert su["service_ratio_pct"] > sv["service_ratio_pct"] * 2.0, (
            f"Expected UAV Rs > 2x VEH Rs: UAV={su['service_ratio_pct']} VEH={sv['service_ratio_pct']}"
        )
        print(
            f"  -> Closed-Loop [SPOR + 5G-LENA]: Rate={s['total_rate_mbps']:6.2f} Mbps | "
            f"R_s={s['service_ratio_pct']:5.1f}% ({s['served_count']}/{s['demanding_count']}) | "
            f"MIMO={mm['gnb_array']}({mm['gnb_elements']}e/{mm['gnb_ports']}p)x{mm['ue_array']} "
            f"BF={mm['beamforming']} RI={mm['avg_rank']:.2f}/{mm['max_rank']} | "
            f"RBG={sp['rbg_occupied_bg']}/{sp['rbg_total']} IoT=+{sp['bg_iot_db']:.2f}dB | "
            f"Sticky={sp['fg_sticky_count']}/{sp['fg_demanding']} Reassign={sp['fg_reassign_count']} "
            f"Meas={sp['fg_measured_snr_count']}/{sp['fg_pool']} | "
            f"SNR(FG={sp['fg_avg_snr_db']:.1f}dB, BG={sp['bg_avg_snr_db']:.1f}dB) | "
            f"Ch={sp.get('channel_model')} LoS={sp.get('avg_los_prob_pct', 0):.1f}% | "
            f"Delay={s['avg_delay_ms']:5.2f}ms PDR={s['pdr_pct']:5.1f}% compute={res['compute_ms']:.1f}ms | "
            f"Next=({targets['uav_1']['wx']}, {targets['uav_1']['wy']}, H={targets['uav_1']['wh']}m)"
        )
        print(
            f"  -> Flip Check  [demand 1->0]   : Reassign={res_flip['split_ue']['fg_reassign_count']} "
            f"Sticky={res_flip['split_ue']['fg_sticky_count']}/{res_flip['split_ue']['fg_demanding']} OK"
        )
        print(
            f"  -> Handover    [move 1850,1850]: Reassign={res_move['split_ue']['fg_reassign_count']} "
            f"Sticky={res_move['split_ue']['fg_sticky_count']}/{res_move['split_ue']['fg_demanding']} OK"
        )
        print(
            f"  -> Parallel 2W [SPOR vs VEH]   : Wall={par_wall_ms:.1f}ms | "
            f"UAV={su['service_ratio_pct']:5.1f}% ({su['total_rate_mbps']:.2f}Mbps, LoS={sp_u['avg_los_prob_pct']:.1f}%, R_5dB={sp_u['coverage_radius_m']:.0f}m) vs "
            f"VEH={sv['service_ratio_pct']:5.1f}% ({sv['total_rate_mbps']:.2f}Mbps, LoS={sp_v['avg_los_prob_pct']:.1f}%, R_5dB={sp_v['coverage_radius_m']:.0f}m)"
        )
    finally:
        sock.close()
        sock_shadow.close()
        for p in (proc, proc_shadow):
            p.terminate()
            try:
                p.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                p.kill()
        bridge.close()

    print("[ALL CHECKS PASSED] Gazebo SDF + SB3 Models + Pure 5G-LENA Split-UE Verified!")


if __name__ == "__main__":
    main()
