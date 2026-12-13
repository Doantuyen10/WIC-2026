#!/usr/bin/env python3
"""
End-to-End Integration Verification for UAV 5G NR Emergency System:
  1. Validates XML structure of Gazebo SDF world & 3D post-disaster urban map + PBR textures
  2. Verifies SHA-256 integrity & loading of the SPOR SB3 model in PPOFleetBridge
  3. Spawns the compiled C++ NS-3 server (`uav_iot_ns3_server`) on a test UDP port and verifies
     live closed-loop JSON co-simulation for `spor` and `vehicle_direct` (direct vehicle-to-user 5G).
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

    print("[3/3] Testing Live Closed-Loop Co-Simulation with C++ NS-3 Server...")
    ns3_bin = PROJECT_DIR / "ns3_sim" / "uav_iot_ns3_server"
    test_port = 19999
    proc = subprocess.Popen(
        [str(ns3_bin), f"--port={test_port}"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(1.0)
    try:
        time.sleep(0.4)
        rng = np.random.default_rng(123)
        users_xy = rng.uniform(250.0, 1750.0, size=(30, 2))
        demands = (rng.random(30) < 0.75).astype(int).tolist()
        iot_telemetry = {
            "users": [
                {"id": f"user_{i+1:02d}", "idx": i, "x": float(users_xy[i, 0]), "y": float(users_xy[i, 1]), "demand": demands[i]}
                for i in range(30)
            ]
        }
        # Place UAV near center (0, 0, 19m Gazebo <-> 1000, 1000, 95m Wireless)
        uav_poses = {"uav_1": {"x": 0.0, "y": 0.0, "z": 19.0, "vx": 0.0, "vy": 0.0, "vz": 0.0, "motors_enabled": True}}

        # Initial NS-3 query
        req0 = {
            "deterministic": True,
            "uav": [1000.0, 1000.0, 95.0],
            "users": users_xy.ravel().tolist(),
            "demands": demands,
        }
        sock.sendto(json.dumps(req0).encode("utf-8"), ("127.0.0.1", test_port))
        raw0, _ = sock.recvfrom(65535)
        ns3_state = json.loads(raw0.decode("utf-8"))

        for algo in ("spor",):
            bridge.set_algorithm(algo)
            targets, alloc, metrics = bridge.step_closed_loop(uav_poses, iot_telemetry, ns3_state)
            req = {
                "deterministic": True,
                "uav": [1000.0, 1000.0, 95.0],
                "users": users_xy.ravel().tolist(),
                "demands": demands,
                "assoc": alloc["assoc"],
                "bw": alloc["bw"],
            }
            sock.sendto(json.dumps(req).encode("utf-8"), ("127.0.0.1", test_port))
            raw, _ = sock.recvfrom(65535)
            res = json.loads(raw.decode("utf-8"))
            s = res["summary"]
            bw_sum = sum(u["bw_ratio"] for u in res["users"])
            if s["served_count"] > 0:
                assert abs(bw_sum - 1.0) < 0.03, f"Bandwidth sum != 1.0: {bw_sum}"
            print(
                f"  -> Closed-Loop [{algo.upper():5s}]: NS-3 Rate={s['total_rate_mbps']:6.2f} Mbps | "
                f"ServiceRatio={s['service_ratio_pct']:5.1f}% ({s['served_count']}/{s['demanding_count']}) | "
                f"Next Target=({targets['uav_1']['wx']}, {targets['uav_1']['wy']}, H={targets['uav_1']['wh']}m)"
            )

        # Verify Direct Vehicle-to-User 5G NR mode
        req_veh = {
            "deterministic": True,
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
            f"  -> Direct Mode [VEH  ]: NS-3 Rate={sv['total_rate_mbps']:6.2f} Mbps | "
            f"ServiceRatio={sv['service_ratio_pct']:5.1f}% ({sv['served_count']}/{sv['demanding_count']})"
        )
    finally:
        sock.close()
        proc.terminate()
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        bridge.close()

    print("[ALL CHECKS PASSED] Gazebo SDF + SB3 Models + C++ NS-3 Closed-Loop Co-Simulation Verified!")


if __name__ == "__main__":
    main()
