#!/usr/bin/env python3
"""
End-to-End Integration Verification for UAV 5G-LENA NR Emergency System:
  1. Validates XML structure of Gazebo SDF world & 3D post-disaster urban map + PBR textures
  2. Verifies SHA-256 integrity & loading of the SPOR SB3 model in PPOFleetBridge
  3. Spawns the compiled C++ 5G-LENA Split-UE server (`uav_iot_5glena_server`) and verifies
     live closed-loop JSON co-simulation for `spor` and `vehicle_direct` at J = 60 UEs.
"""

import json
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

    print("[3/3] Testing Live Closed-Loop Co-Simulation with 5G-LENA Split-UE (`uav_iot_5glena_server`)...")
    lena_bin = PROJECT_DIR / "ns3_sim" / "uav_iot_5glena_server"
    assert lena_bin.is_file(), f"Missing {lena_bin} (run scripts/build_5glena_server.sh)"
    test_port = 19998
    proc = subprocess.Popen(
        [str(lena_bin), f"--port={test_port}", "--window-ms=20", "--numerology=0", "--fg-users=8", "--max-users=80"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(10.0)
    try:
        deadline = time.time() + 15.0
        while time.time() < deadline:
            line = proc.stdout.readline()
            if not line or "Ready on UDP" in line:
                break
        rng = np.random.default_rng(123)
        users_xy = rng.uniform(350.0, 1650.0, size=(60, 2))
        demands = (rng.random(60) < 0.5).astype(int).tolist()
        iot_telemetry = {
            "users": [
                {"id": f"user_{i+1:02d}", "idx": i, "x": float(users_xy[i, 0]), "y": float(users_xy[i, 1]), "demand": demands[i]}
                for i in range(60)
            ]
        }
        uav_poses = {"uav_1": {"x": 0.0, "y": 0.0, "z": 15.0, "vx": 0.0, "vy": 0.0, "vz": 0.0, "motors_enabled": True}}

        req0 = {
            "uav": [1000.0, 1000.0, 75.0],
            "users": users_xy.ravel().tolist(),
            "demands": demands,
        }
        sock.sendto(json.dumps(req0).encode("utf-8"), ("127.0.0.1", test_port))
        ns3_state = json.loads(sock.recvfrom(65535)[0].decode("utf-8"))

        bridge.set_algorithm("spor")
        res = None
        targets = None
        for _ in range(2):
            targets, alloc, _ = bridge.step_closed_loop(uav_poses, iot_telemetry, ns3_state)
            req = {
                "uav": [1000.0, 1000.0, 75.0],
                "users": users_xy.ravel().tolist(),
                "demands": demands,
                "assoc": alloc["assoc"],
                "bw": alloc["bw"],
            }
            sock.sendto(json.dumps(req).encode("utf-8"), ("127.0.0.1", test_port))
            res = json.loads(sock.recvfrom(65535)[0].decode("utf-8"))
            ns3_state = res

        s = res["summary"]
        sp = res["split_ue"]
        assert len(res["users"]) == 60, f"Expected 60 users, got {len(res['users'])}"
        assert sp["mode"] == "MULTI_FIDELITY_SPLIT_UE", f"Unexpected mode: {sp}"
        assert sp["rbg_occupied_bg"] > 0, f"Expected background RBG occupancy > 0: {sp}"
        assert s["rx_packets"] > 0 and s["total_rate_mbps"] > 0.0, f"Unexpected summary: {s}"
        assert res["compute_ms"] < 250.0, f"Expected real-time compute_ms < 250ms, got {res['compute_ms']}"
        print(
            f"  -> Closed-Loop [SPOR + 5G-LENA]: Rate={s['total_rate_mbps']:6.2f} Mbps | "
            f"R_s={s['service_ratio_pct']:5.1f}% ({s['served_count']}/{s['demanding_count']}) | "
            f"RBG={sp['rbg_occupied_bg']}/{sp['rbg_total']} IoT=+{sp['bg_iot_db']:.2f}dB | "
            f"Delay={s['avg_delay_ms']:5.2f}ms PDR={s['pdr_pct']:5.1f}% compute={res['compute_ms']:.1f}ms | "
            f"Next=({targets['uav_1']['wx']}, {targets['uav_1']['wy']}, H={targets['uav_1']['wh']}m)"
        )

        req_veh = {
            "direct_vehicle": True,
            "uav": [350.0, 350.0, 1.7],
            "users": users_xy.ravel().tolist(),
            "demands": demands,
        }
        sock.sendto(json.dumps(req_veh).encode("utf-8"), ("127.0.0.1", test_port))
        res_veh = json.loads(sock.recvfrom(65535)[0].decode("utf-8"))
        assert res_veh["backhaul"]["status"] == "DIRECT_TX"
        sv = res_veh["summary"]
        print(
            f"  -> Direct Mode [VEH  + 5G-LENA]: Rate={sv['total_rate_mbps']:6.2f} Mbps | "
            f"R_s={sv['service_ratio_pct']:5.1f}% ({sv['served_count']}/{sv['demanding_count']}) | "
            f"compute={res_veh['compute_ms']:.1f}ms"
        )
    finally:
        sock.close()
        proc.terminate()
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        bridge.close()

    print("[ALL CHECKS PASSED] Gazebo SDF + SB3 Models + Pure 5G-LENA Split-UE Verified!")


if __name__ == "__main__":
    main()
