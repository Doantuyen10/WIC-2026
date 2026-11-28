#!/usr/bin/env python3
"""
ROS 2 Node: 3-UAV Fleet Flight & Relay Trajectory Controller
Controls uav_1, uav_2, uav_3 in Gazebo Sim 8 via velocity commands (/uav_X/cmd_vel),
motor enable (/uav_X/enable), and tracks 3D odometry (/uav_X/odom).

Supports full flight modes controllable from the Live Web Dashboard:
  - 'standby' : Parked on the 3 Helipads with motors disarmed, ready for Takeoff
  - 'takeoff' : (Cất cánh) Spins up motors and climbs vertically to cruise altitude (12.5m - 15m)
  - 'patrol'  : (Bay tuần tra) Smooth figure-8 / elliptical patrol over each IoT cluster
  - 'hover'   : (Đứng yên) Holds current 3D position in mid-air
  - 'land'    : (Hạ cánh) Returns to Helipad, descends smoothly to ground, and disarms motors
  - 'optimal' : (Tối ưu SNR) Moves to SNR-optimal 2-hop relay position between IoT cluster and Base Station
  - 'ppo'     : (Tự lái PPO) Closed-loop Deep RL PPO trajectory optimization with live NS-3 feedback
  - 'manual'  : Flies individual UAVs to user-clicked (x, y, z) waypoints
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool


BASE_STATION_POS = (0.0, -52.0, 11.0)

UAV_CONFIGS = {
    "uav_1": {
        "spawn": (-36.5, 26.5, 0.32),
        "cluster_center": (-36.5, 26.5),
        "optimal_relay": (-27.5, 11.0, 15.0),
        "cruise_alt": 14.0,
        "orbit_rx": 11.5,
        "orbit_ry": 9.5,
        "omega": 0.22,
        "phase": 0.0,
    },
    "uav_2": {
        "spawn": (36.5, 26.5, 0.32),
        "cluster_center": (36.5, 26.5),
        "optimal_relay": (27.5, 11.0, 15.5),
        "cruise_alt": 15.0,
        "orbit_rx": 11.5,
        "orbit_ry": 9.5,
        "omega": 0.22,
        "phase": 2.094,
    },
    "uav_3": {
        "spawn": (0.0, -13.5, 0.32),
        "cluster_center": (0.0, -13.5),
        "optimal_relay": (0.0, -24.5, 13.0),
        "cruise_alt": 12.5,
        "orbit_rx": 13.5,
        "orbit_ry": 7.5,
        "omega": 0.24,
        "phase": 4.188,
    },
}


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class UAVFleetController(Node):
    def __init__(self):
        super().__init__("uav_fleet_controller")

        # Start parked on the Helipads waiting for user to click "Cất cánh" (Takeoff)
        self.mode = "standby"
        self.mode_start_time = time.time()

        self.uav_states = {}
        self.cmd_pubs = {}
        self.enable_pubs = {}
        self.pose_pubs = {}
        self.odom_subs = []

        for uav_id, cfg in UAV_CONFIGS.items():
            sx, sy, sz = cfg["spawn"]
            self.uav_states[uav_id] = {
                "x": sx,
                "y": sy,
                "z": sz,
                "yaw": 0.0,
                "vx": 0.0,
                "vy": 0.0,
                "vz": 0.0,
                "target_x": sx,
                "target_y": sy,
                "target_z": sz,
                "manual_target": None,
                "ppo_target": None,
                "odom_received": False,
                "odom_is_relative": None,
                "motors_enabled": False,
            }

            self.cmd_pubs[uav_id] = self.create_publisher(
                Twist, f"/{uav_id}/cmd_vel", 10
            )
            self.enable_pubs[uav_id] = self.create_publisher(
                Bool, f"/{uav_id}/enable", 10
            )
            self.pose_pubs[uav_id] = self.create_publisher(
                PoseStamped, f"/{uav_id}/world_pose", 10
            )

            sub = self.create_subscription(
                Odometry,
                f"/{uav_id}/odom",
                lambda msg, uid=uav_id: self.on_odom(msg, uid),
                10,
            )
            self.odom_subs.append(sub)

        self.fleet_state_pub = self.create_publisher(
            String, "/uav_fleet/state", 10
        )
        self.cmd_sub = self.create_subscription(
            String, "/uav_fleet/command", self.on_command, 10
        )
        self.ppo_target_sub = self.create_subscription(
            String, "/uav_fleet/ppo_targets", self.on_ppo_targets, 10
        )

        self.control_timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            "UAV Fleet Controller ready on Helipads (mode=standby). Click 'Cất cánh' on Web Dashboard!"
        )

    def on_odom(self, msg: Odometry, uav_id: str):
        st = self.uav_states[uav_id]
        sx, sy, sz = UAV_CONFIGS[uav_id]["spawn"]

        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oz = msg.pose.pose.position.z

        if st["odom_is_relative"] is None:
            dist_from_origin = math.hypot(ox, oy)
            dist_from_spawn = math.hypot(ox - sx, oy - sy)
            st["odom_is_relative"] = dist_from_origin < dist_from_spawn

        if st["odom_is_relative"]:
            st["x"] = sx + ox
            st["y"] = sy + oy
            st["z"] = max(0.30, sz + oz)
        else:
            st["x"] = ox
            st["y"] = oy
            st["z"] = max(0.30, oz)

        q = msg.pose.pose.orientation
        st["yaw"] = quat_to_yaw(q.x, q.y, q.z, q.w)
        st["vx"] = msg.twist.twist.linear.x
        st["vy"] = msg.twist.twist.linear.y
        st["vz"] = msg.twist.twist.linear.z
        st["odom_received"] = True

    def on_ppo_targets(self, msg: String):
        try:
            data = json.loads(msg.data)
            for uid, tgt in data.get("targets", {}).items():
                if uid in self.uav_states and "x" in tgt and "y" in tgt:
                    tz = float(tgt.get("z", UAV_CONFIGS[uid]["cruise_alt"]))
                    self.uav_states[uid]["ppo_target"] = (
                        float(tgt["x"]),
                        float(tgt["y"]),
                        tz,
                    )
        except Exception:
            pass

    def on_command(self, msg: String):
        try:
            data = json.loads(msg.data)
            cmd_mode = data.get("mode")
            valid_modes = ("standby", "takeoff", "patrol", "hover", "land", "optimal", "ppo", "manual")
            if cmd_mode in valid_modes:
                self.mode = cmd_mode
                self.mode_start_time = time.time()
                self.get_logger().info(f"Switched UAV fleet flight mode -> {self.mode}")

                if cmd_mode == "takeoff":
                    for uid, st in self.uav_states.items():
                        sx, sy, _ = UAV_CONFIGS[uid]["spawn"]
                        # If on the ground, take off above spawn pad; otherwise climb at current XY
                        if st["z"] < 2.0:
                            st["target_x"] = sx
                            st["target_y"] = sy
                        else:
                            st["target_x"] = st["x"]
                            st["target_y"] = st["y"]
                        st["target_z"] = UAV_CONFIGS[uid]["cruise_alt"]

                elif cmd_mode == "hover":
                    for uid, st in self.uav_states.items():
                        st["target_x"] = st["x"]
                        st["target_y"] = st["y"]
                        st["target_z"] = UAV_CONFIGS[uid]["cruise_alt"] if st["z"] < 1.5 else st["z"]

            if "uav_id" in data and "x" in data and "y" in data:
                uid = data["uav_id"]
                if uid in self.uav_states:
                    tx = float(data["x"])
                    ty = float(data["y"])
                    tz = float(data.get("z", UAV_CONFIGS[uid]["cruise_alt"]))
                    self.uav_states[uid]["manual_target"] = (tx, ty, tz)
                    self.mode = "manual"
                    self.get_logger().info(
                        f"Manual waypoint set for {uid} -> ({tx:.1f}, {ty:.1f}, {tz:.1f})"
                    )
        except Exception as exc:
            self.get_logger().warning(f"Invalid command JSON: {exc}")

    def compute_target(self, uav_id: str, elapsed: float):
        cfg = UAV_CONFIGS[uav_id]
        st = self.uav_states[uav_id]
        sx, sy, sz = cfg["spawn"]
        cx, cy = cfg["cluster_center"]
        alt = cfg["cruise_alt"]

        if self.mode == "standby":
            return (sx, sy, sz)

        if self.mode == "takeoff":
            return (st["target_x"], st["target_y"], alt)

        if self.mode == "hover":
            return (st["target_x"], st["target_y"], st["target_z"])

        if self.mode == "land":
            # Phase 1: Fly horizontally back over the Helipad (sx, sy) before descending
            horiz_dist = math.hypot(st["x"] - sx, st["y"] - sy)
            if horiz_dist > 1.5 and st["z"] > 3.0:
                return (sx, sy, max(st["z"], 10.0))
            # Phase 2: Descend vertically onto the Helipad
            return (sx, sy, sz)

        if self.mode == "optimal":
            return cfg["optimal_relay"]

        if self.mode == "ppo":
            if st["z"] < 6.5:
                if st["z"] < 2.0:
                    return (sx, sy, alt)
                return (st["x"], st["y"], alt)
            if st["ppo_target"] is not None:
                return st["ppo_target"]
            return cfg["optimal_relay"]

        if self.mode == "manual" and st["manual_target"] is not None:
            return st["manual_target"]

        # 'patrol' mode:
        # First climb to safe altitude if currently near the ground
        if st["z"] < 6.5:
            return (cx, cy, alt)

        angle = elapsed * cfg["omega"] + cfg["phase"]
        bx = cx * 0.85
        by = cy * 0.82 - 3.0
        tx = bx + cfg["orbit_rx"] * math.cos(angle)
        ty = by + cfg["orbit_ry"] * math.sin(2.0 * angle) * 0.65 + cfg["orbit_ry"] * math.sin(angle) * 0.55
        tz = alt + 1.2 * math.sin(angle * 0.7)
        return (tx, ty, tz)

    def control_loop(self):
        elapsed = time.time() - self.mode_start_time
        dt = 0.05
        fleet_summary = {"mode": self.mode, "uavs": {}}

        for uav_id, cfg in UAV_CONFIGS.items():
            st = self.uav_states[uav_id]
            sx, sy, sz = cfg["spawn"]
            tx, ty, tz = self.compute_target(uav_id, elapsed)
            st["target_x"], st["target_y"], st["target_z"] = tx, ty, tz

            # Check if drone should have motors disarmed (on ground in standby or landed)
            horiz_to_pad = math.hypot(st["x"] - sx, st["y"] - sy)
            is_landed = (self.mode == "standby") or (
                self.mode == "land" and st["z"] <= 0.48 and horiz_to_pad <= 1.8
            )

            en_msg = Bool()
            if is_landed:
                en_msg.data = False
                self.enable_pubs[uav_id].publish(en_msg)
                st["motors_enabled"] = False
                st["vx"] = 0.0
                st["vy"] = 0.0
                st["vz"] = 0.0
                if not st["odom_received"]:
                    st["z"] = sz
            else:
                en_msg.data = True
                self.enable_pubs[uav_id].publish(en_msg)
                st["motors_enabled"] = True

                ex = tx - st["x"]
                ey = ty - st["y"]
                ez = tz - st["z"]

                kp_xy = 0.85
                kp_z = 1.25
                max_vxy = 4.2
                max_vz = 2.8 if self.mode != "land" else 2.0

                # During takeoff or final landing below 4m, keep XY tight
                if st["z"] < 4.0 and self.mode in ("takeoff", "patrol", "ppo"):
                    vx_w = max(-0.8, min(0.8, kp_xy * ex * 0.35))
                    vy_w = max(-0.8, min(0.8, kp_xy * ey * 0.35))
                else:
                    vx_w = max(-max_vxy, min(max_vxy, kp_xy * ex))
                    vy_w = max(-max_vxy, min(max_vxy, kp_xy * ey))

                # Smooth soft touchdown rate when descending near ground
                if self.mode == "land" and st["z"] < 2.5:
                    vz_w = max(-0.85, min(0.5, kp_z * ez))
                else:
                    vz_w = max(-max_vz, min(max_vz, kp_z * ez))

                if not st["odom_received"]:
                    st["x"] += vx_w * dt
                    st["y"] += vy_w * dt
                    st["z"] = max(sz, st["z"] + vz_w * dt)
                    st["vx"] = vx_w
                    st["vy"] = vy_w
                    st["vz"] = vz_w

                yaw = st["yaw"]
                cos_y = math.cos(yaw)
                sin_y = math.sin(yaw)
                vx_body = cos_y * vx_w + sin_y * vy_w
                vy_body = -sin_y * vx_w + cos_y * vy_w

                yaw_err = -yaw
                while yaw_err > math.pi:
                    yaw_err -= 2.0 * math.pi
                while yaw_err < -math.pi:
                    yaw_err += 2.0 * math.pi

                cmd = Twist()
                cmd.linear.x = float(vx_body)
                cmd.linear.y = float(vy_body)
                cmd.linear.z = float(vz_w)
                cmd.angular.z = float(max(-0.8, min(0.8, 1.2 * yaw_err)))
                self.cmd_pubs[uav_id].publish(cmd)

            pose_msg = PoseStamped()
            pose_msg.header.frame_id = "world"
            pose_msg.pose.position.x = float(st["x"])
            pose_msg.pose.position.y = float(st["y"])
            pose_msg.pose.position.z = float(st["z"])
            self.pose_pubs[uav_id].publish(pose_msg)

            fleet_summary["uavs"][uav_id] = {
                "x": round(st["x"], 2),
                "y": round(st["y"], 2),
                "z": round(st["z"], 2),
                "vx": round(st["vx"], 2),
                "vy": round(st["vy"], 2),
                "vz": round(st["vz"], 2),
                "target_x": round(tx, 2),
                "target_y": round(ty, 2),
                "target_z": round(tz, 2),
                "odom_active": st["odom_received"],
                "motors_enabled": st["motors_enabled"],
            }

        state_msg = String()
        state_msg.data = json.dumps(fleet_summary)
        self.fleet_state_pub.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = UAVFleetController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
