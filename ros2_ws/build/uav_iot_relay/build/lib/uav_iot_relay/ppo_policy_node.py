#!/usr/bin/env python3
"""
ROS 2 Node: Closed-Loop SB3 Trajectory & OFDMA Resource Allocation Controller (`ppo_policy_node`)
Supports live switching between `aspor`, `spor`, `ppo`, `ddpg`, and `fp`,
publishing 3D UAV targets to `/uav_fleet/ppo_targets`, OFDMA bandwidth/association
to `/uav_fleet/resource_alloc`, and DRL/energy telemetry to `/ppo/metrics`.
"""

import json
import os
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def _detect_project_dir() -> Path:
    env_dir = os.environ.get("PBL3_PROJECT_DIR")
    if env_dir and Path(env_dir).is_dir():
        return Path(env_dir)
    for parent in Path(__file__).resolve().parents:
        if (parent / "ppo").is_dir() and (parent / "models").is_dir():
            return parent
    return Path("/home/minh/Documents/PBL3_LTM3/PBL3")


PROJECT_DIR = _detect_project_dir()
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.ppo_bridge import PPOFleetBridge
from ppo.uav_relay_env import POLICY_DT

DRL_MODES = ("aspor", "spor", "ppo", "ddpg", "fp")


class PPOPolicyNode(Node):
    def __init__(self):
        super().__init__("ppo_policy_node")

        self.declare_parameter("ppo_dir", str(PROJECT_DIR / "ppo"))
        self.declare_parameter("verify_hashes", True)
        ppo_dir = Path(self.get_parameter("ppo_dir").value)
        verify_hashes = bool(self.get_parameter("verify_hashes").value)

        self.flight_mode = "standby"
        self.uav_poses = {}
        self.latest_iot_telemetry = None
        self.latest_ns3_state = None
        self.bridge = None
        self.init_error = None

        try:
            self.bridge = PPOFleetBridge(ppo_dir, verify_hashes=verify_hashes)
            self.get_logger().info(
                f"SB3 Policy Node ready (contract={self.bridge.meta['contract']}, "
                f"models={list(self.bridge.models.keys())}, hashes_verified={self.bridge.hashes_verified})"
            )
        except Exception as exc:
            self.init_error = str(exc)
            self.get_logger().error(f"Failed to initialize PPOFleetBridge: {exc}")

        self.fleet_sub = self.create_subscription(
            String, "/uav_fleet/state", self.on_fleet_state, 10
        )
        self.iot_sub = self.create_subscription(
            String, "/iot/telemetry", self.on_iot_telemetry, 10
        )
        self.ns3_sub = self.create_subscription(
            String, "/ns3/network_state", self.on_ns3_state, 10
        )

        self.target_pub = self.create_publisher(String, "/uav_fleet/ppo_targets", 10)
        self.alloc_pub = self.create_publisher(String, "/uav_fleet/resource_alloc", 10)
        self.metrics_pub = self.create_publisher(String, "/ppo/metrics", 10)

        self.timer = self.create_timer(POLICY_DT, self.policy_step)  # 2.0 Hz

    def on_fleet_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.flight_mode = data.get("mode", self.flight_mode)
            self.uav_poses = data.get("uavs", self.uav_poses)
        except Exception:
            pass

    def on_iot_telemetry(self, msg: String):
        try:
            self.latest_iot_telemetry = json.loads(msg.data)
        except Exception:
            pass

    def on_ns3_state(self, msg: String):
        try:
            self.latest_ns3_state = json.loads(msg.data)
        except Exception:
            pass

    def policy_step(self):
        if self.bridge is None:
            err_msg = String()
            err_msg.data = json.dumps(
                {"active": False, "error": self.init_error or "SB3 bridge unavailable"}
            )
            self.metrics_pub.publish(err_msg)
            return

        if not self.uav_poses:
            return

        if self.flight_mode in DRL_MODES:
            self.bridge.set_algorithm(self.flight_mode)
            targets, resource_alloc, metrics = self.bridge.step_closed_loop(
                self.uav_poses,
                self.latest_iot_telemetry,
                self.latest_ns3_state,
                dt=POLICY_DT,
            )
            tgt_msg = String()
            tgt_msg.data = json.dumps({"targets": targets})
            self.target_pub.publish(tgt_msg)

            alloc_msg = String()
            alloc_msg.data = json.dumps(resource_alloc)
            self.alloc_pub.publish(alloc_msg)
        else:
            metrics = self.bridge.update_energy_only(
                self.uav_poses, self.latest_ns3_state, dt=POLICY_DT
            )

        met_msg = String()
        met_msg.data = json.dumps(metrics)
        self.metrics_pub.publish(met_msg)

    def destroy_node(self):
        if self.bridge is not None:
            self.bridge.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PPOPolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
