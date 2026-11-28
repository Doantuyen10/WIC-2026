#!/usr/bin/env python3
"""
ROS 2 Node: Closed-Loop PPO Policy Controller (ppo_policy_node)
Subscribes to /uav_fleet/state (Gazebo 3D odometry) and /ns3/network_state (NS-3 SNR/PDR/Tput),
runs Stable-Baselines3 PPO inference for uav_1, uav_2, uav_3 via PPOFleetBridge,
publishes target waypoints to /uav_fleet/ppo_targets and RL/energy telemetry to /ppo/metrics.
"""

import json
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

PROJECT_DIR = Path("/home/doantuyen/uav_relay_ros2_ns3")
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from ppo.ppo_bridge import PPOFleetBridge
from ppo.uav_relay_env import POLICY_DT


class PPOPolicyNode(Node):
    def __init__(self):
        super().__init__("ppo_policy_node")

        self.declare_parameter("ppo_dir", str(PROJECT_DIR / "ppo"))
        self.declare_parameter("verify_hashes", True)
        ppo_dir = Path(self.get_parameter("ppo_dir").value)
        verify_hashes = bool(self.get_parameter("verify_hashes").value)

        self.flight_mode = "standby"
        self.uav_poses = {}
        self.latest_ns3_state = None
        self.bridge = None
        self.init_error = None

        try:
            self.bridge = PPOFleetBridge(ppo_dir, verify_hashes=verify_hashes)
            self.get_logger().info(
                f"PPO Policy Node ready (contract={self.bridge.meta['contract']}, "
                f"checkpoint={self.bridge.meta['selected_checkpoint_steps']} steps, "
                f"hashes_verified={self.bridge.hashes_verified})"
            )
        except Exception as exc:
            self.init_error = str(exc)
            self.get_logger().error(f"Failed to initialize PPOFleetBridge: {exc}")

        self.fleet_sub = self.create_subscription(
            String, "/uav_fleet/state", self.on_fleet_state, 10
        )
        self.ns3_sub = self.create_subscription(
            String, "/ns3/network_state", self.on_ns3_state, 10
        )

        self.target_pub = self.create_publisher(String, "/uav_fleet/ppo_targets", 10)
        self.metrics_pub = self.create_publisher(String, "/ppo/metrics", 10)

        self.timer = self.create_timer(POLICY_DT, self.policy_step)  # 2.0 Hz (dt = 0.5 s)

    def on_fleet_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.flight_mode = data.get("mode", self.flight_mode)
            self.uav_poses = data.get("uavs", self.uav_poses)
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
                {"active": False, "error": self.init_error or "PPO bridge unavailable"}
            )
            self.metrics_pub.publish(err_msg)
            return

        if not self.uav_poses:
            return

        if self.flight_mode == "ppo":
            targets, metrics = self.bridge.step_fleet(
                self.uav_poses, self.latest_ns3_state, dt=POLICY_DT
            )
            tgt_msg = String()
            tgt_msg.data = json.dumps({"targets": targets})
            self.target_pub.publish(tgt_msg)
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
