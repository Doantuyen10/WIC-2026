#!/usr/bin/env python3
"""
ROS 2 Node: Emergency Ground User Mobility & Dynamic Service Demand Simulator (`iot_network_node`)
Implements Section 2.1 of Chu et al. (Drones 2026, 10, 233) AND synchronizes all moving
ground users (`user_01` .. `user_80`) live into Gazebo Sim 8 in real time (10 Hz):
  - Red 3D Avatar + Red SOS Cube (`user_dem_XX`) when rho_j(t) = 1 (active emergency demand)
  - Purple 3D Avatar + Purple Sphere (`user_idle_XX`) when rho_j(t) = 0 (no active demand)
  - 100% position-synchronized between Gazebo 3D (`[-100, 100] m`) and Web Dashboard (`[0, 2000] m`).
"""

import json
import math
import os
import threading
import time

# Must be set before importing gz.msgs10 when newer pip protobuf is present
os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
    GZ_TRANSPORT_AVAILABLE = True
except Exception:
    GZ_TRANSPORT_AVAILABLE = False


AREA_SIZE_M = 5000.0
SCALE_XY = 25.0
LOW_BOUND = 225.0
HIGH_BOUND = 4775.0
MAX_GZ_USERS = 80
T_MIN = 2
T_MAX = 6

ROLES = (
    "Civilian SOS",
    "Medical Team",
    "Fire Rescue",
    "Search & Rescue",
    "Field Sensor",
    "Shelter Terminal",
)


class IoTNetworkNode(Node):
    def __init__(self):
        super().__init__("iot_network_node")

        self.num_users = 30
        self.demand_prob = 0.5
        self.v_rms = 4.5  # Visible smooth rescue motion across 5 km x 5 km regional flood area
        self.mobility_enabled = True
        self.rng = np.random.default_rng(2026)

        self.agg_pub = self.create_publisher(String, "/iot/telemetry", 10)
        self.cfg_sub = self.create_subscription(
            String, "/emergency/config", self.on_config, 10
        )

        self._lock = threading.Lock()
        self._latest_pose_snapshot = None
        self._stop_gz = False
        self._gz_node = None
        self._gz_service = "/world/uav_iot_relay_world/set_pose_vector"

        self._reset_population()

        if GZ_TRANSPORT_AVAILABLE:
            try:
                self._gz_node = GzNode()
                self._gz_thread = threading.Thread(
                    target=self._gz_sync_worker, daemon=True
                )
                self._gz_thread.start()
                self.get_logger().info(
                    "Gazebo 3D Live User Mobility Sync ENABLED (/world/uav_iot_relay_world/set_pose_vector)."
                )
            except Exception as exc:
                self.get_logger().warning(f"Could not start Gazebo Pose_V sync: {exc}")

        self.slot_accum = 0.0
        self.pub_accum = 0.0
        # 10 Hz physics & 3D visual update for smooth motion in Gazebo & Web UI
        self.timer = self.create_timer(0.1, self.step_users)
        self.get_logger().info(
            f"Started Emergency User Mobility & Poisson Service Node (J={self.num_users}, P_i={self.demand_prob})."
        )

    def _reset_population(self):
        with self._lock:
            # Multi-commune flooded village clusters inside 5 km x 5 km district (80% clustered, 20% scattered)
            centers = self.rng.uniform(750.0, AREA_SIZE_M - 750.0, size=(2, 2))
            n_clustered = int(round(0.8 * self.num_users))
            n_scatter = self.num_users - n_clustered
            parts = []
            if n_clustered > 0:
                c_idx = self.rng.integers(0, 2, size=n_clustered)
                parts.append(centers[c_idx] + self.rng.normal(0.0, 520.0, size=(n_clustered, 2)))
            if n_scatter > 0:
                parts.append(self.rng.uniform(LOW_BOUND + 60.0, HIGH_BOUND - 60.0, size=(n_scatter, 2)))
            self.user_xy = np.clip(np.vstack(parts), LOW_BOUND, HIGH_BOUND)
            self.user_vel = self.rng.normal(0.0, self.v_rms, size=(self.num_users, 2))
            mean_dur = 0.5 * (T_MIN + T_MAX)
            p_stat = (self.demand_prob * mean_dur) / (
                1.0 + self.demand_prob * (mean_dur - 1.0)
            )
            self.demands = (self.rng.random(self.num_users) < p_stat).astype(np.int32)
            self.rem_slots = np.where(
                self.demands == 1,
                self.rng.integers(1, T_MAX + 1, size=self.num_users),
                0,
            ).astype(np.int32)
            if self.demands.sum() == 0:
                self.demands[0] = 1
                self.rem_slots[0] = T_MIN
            self._capture_gz_snapshot()

    def _capture_gz_snapshot(self):
        self._latest_pose_snapshot = (
            self.num_users,
            self.user_xy.copy(),
            self.user_vel.copy(),
            self.demands.copy(),
        )

    def _gz_sync_worker(self):
        """Background 10 Hz pusher updating all 3D user avatars in Gazebo Sim 8 via Pose_V."""
        last_parked_count = 0
        while not self._stop_gz:
            snap = self._latest_pose_snapshot
            if snap is None or self._gz_node is None:
                time.sleep(0.1)
                continue

            n_u, xy, vel, dem = snap
            req = Pose_V()

            for i in range(n_u):
                gx = (float(xy[i, 0]) / SCALE_XY) - 100.0
                gy = (float(xy[i, 1]) / SCALE_XY) - 100.0
                yaw = math.atan2(float(vel[i, 1]), float(vel[i, 0]))
                qz = math.sin(0.5 * yaw)
                qw = math.cos(0.5 * yaw)
                is_dem = int(dem[i]) == 1

                p_dem = req.pose.add()
                p_dem.name = f"user_dem_{i + 1:02d}"
                p_dem.position.x = gx
                p_dem.position.y = gy
                p_dem.position.z = 0.0 if is_dem else -15.0
                p_dem.orientation.z = qz
                p_dem.orientation.w = qw

                p_idl = req.pose.add()
                p_idl.name = f"user_idle_{i + 1:02d}"
                p_idl.position.x = gx
                p_idl.position.y = gy
                p_idl.position.z = -15.0 if is_dem else 0.0
                p_idl.orientation.z = qz
                p_idl.orientation.w = qw

            # If user count J decreased (e.g. 60 -> 20), hide unused avatars underground
            if last_parked_count != n_u:
                for i in range(n_u, MAX_GZ_USERS):
                    for prefix in ("user_dem", "user_idle"):
                        p_hide = req.pose.add()
                        p_hide.name = f"{prefix}_{i + 1:02d}"
                        p_hide.position.x = -95.0
                        p_hide.position.y = -95.0
                        p_hide.position.z = -15.0
                        p_hide.orientation.w = 1.0
                last_parked_count = n_u

            try:
                self._gz_node.request(self._gz_service, req, Pose_V, GzBoolean, 60)
            except Exception:
                pass

            time.sleep(0.1)

    def on_config(self, msg: String):
        try:
            data = json.loads(msg.data)
            if "num_users" in data:
                new_j = int(np.clip(int(data["num_users"]), 10, MAX_GZ_USERS))
                if new_j != self.num_users:
                    self.num_users = new_j
                    self._reset_population()
                    self.get_logger().info(f"Updated emergency user count J -> {self.num_users}")
            if "demand_prob" in data:
                self.demand_prob = float(np.clip(float(data["demand_prob"]), 0.05, 0.95))
                self.get_logger().info(f"Updated Poisson demand probability P_i -> {self.demand_prob:.2f}")
            if "mobility_enabled" in data:
                self.mobility_enabled = bool(data["mobility_enabled"])
        except Exception as exc:
            self.get_logger().warning(f"Invalid /emergency/config JSON: {exc}")

    def step_users(self):
        dt = 0.1
        with self._lock:
            if self.mobility_enabled:
                # Smooth Maxwell-Boltzmann 2D velocity process + boundary reflection
                alpha = 0.96
                noise = self.rng.normal(0.0, self.v_rms, size=(self.num_users, 2))
                self.user_vel = alpha * self.user_vel + math.sqrt(1.0 - alpha * alpha) * noise
                # Real-time visual motion scaling (4x slot speed so movement across 2000m is clearly visible live)
                next_xy = self.user_xy + self.user_vel * (dt * 6.0)
                for axis in (0, 1):
                    under = next_xy[:, axis] < LOW_BOUND
                    if np.any(under):
                        next_xy[under, axis] = 2.0 * LOW_BOUND - next_xy[under, axis]
                        self.user_vel[under, axis] *= -1.0
                    over = next_xy[:, axis] > HIGH_BOUND
                    if np.any(over):
                        next_xy[over, axis] = 2.0 * HIGH_BOUND - next_xy[over, axis]
                        self.user_vel[over, axis] *= -1.0
                self.user_xy = np.clip(next_xy, LOW_BOUND, HIGH_BOUND)

            self.slot_accum += dt
            if self.slot_accum >= 2.0:
                self.slot_accum = 0.0
                active = self.demands == 1
                idle = ~active
                self.rem_slots[active] -= 1
                done = active & (self.rem_slots <= 0)
                self.demands[done] = 0
                self.rem_slots[done] = 0

                arrivals = idle & (self.rng.random(self.num_users) < self.demand_prob)
                if np.any(arrivals):
                    self.demands[arrivals] = 1
                    self.rem_slots[arrivals] = self.rng.integers(
                        T_MIN, T_MAX + 1, size=int(arrivals.sum())
                    )
                if self.demands.sum() == 0:
                    k0 = int(self.rng.integers(0, self.num_users))
                    self.demands[k0] = 1
                    self.rem_slots[k0] = T_MIN

            self._capture_gz_snapshot()

            self.pub_accum += dt
            if self.pub_accum < 0.2:
                return
            self.pub_accum = 0.0

            users_out = []
            for idx in range(self.num_users):
                users_out.append(
                    {
                        "id": f"user_{idx + 1:02d}",
                        "idx": idx,
                        "x": round(float(self.user_xy[idx, 0]), 2),
                        "y": round(float(self.user_xy[idx, 1]), 2),
                        "vx": round(float(self.user_vel[idx, 0]), 2),
                        "vy": round(float(self.user_vel[idx, 1]), 2),
                        "demand": int(self.demands[idx]),
                        "rem_slots": int(self.rem_slots[idx]),
                        "role": ROLES[idx % len(ROLES)],
                    }
                )

            num_u = self.num_users
            d_prob = self.demand_prob
            mob_en = self.mobility_enabled

        msg = String()
        msg.data = json.dumps(
            {
                "timestamp": round(time.time(), 2),
                "num_users": num_u,
                "demand_prob": d_prob,
                "mobility_enabled": mob_en,
                "users": users_out,
            }
        )
        self.agg_pub.publish(msg)

    def destroy_node(self):
        self._stop_gz = True
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IoTNetworkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
