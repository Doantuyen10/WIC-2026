#!/usr/bin/env python3
"""
ROS 2 Node: Single-UAV Aerial Base Station Flight Controller (`uav_fleet_controller`)
Controls `uav_1` in Gazebo Sim 8 (200m x 200m <-> 2000m x 2000m wireless domain).

Supported modes controllable live from Web Dashboard & ROS 2 CLI:
  - `standby` : Parked on Emergency Command Helipad (-106, -106, 0.34m) <-> (-150, -150)
  - `takeoff` : Climbs above Helipad to 15.0m Gazebo (75m wireless)
  - `hover`   : Holds current 3D pose
  - `patrol`  : Patrols circular/figure-8 path over the disaster area
  - `land`    : Returns to Helipad (-106, -106) and lands smoothly
  - `spor`    : Primary SB3 SFE-PPO + SGDR (5G NR A2G OFDMA)
  - `spor`    : Baseline Paper (Chu et al., 2026) 256x256 SFE-PPO
  - `ppo`     : Standard SB3 PPO without SFE
  - `ddpg`    : Standard SB3 Off-Policy DDPG
  - `fp`      : Fixed-Position Strategy over Helipad (-150, -150, 75m)
  - `manual`  : Flies to user-clicked point on the disaster map
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool


HELIPAD_SPAWN = (-106.0, -106.0, 0.34)
CRUISE_ALT_GZ = 15.0  # 15m Gazebo = 75m Wireless (range [10m..20m] <-> [50m..100m])
DRL_MODES = ("spor",)
VALID_MODES = ("standby", "takeoff", "hover", "patrol", "land", "manual", "vehicle_direct") + DRL_MODES


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class UAVFleetController(Node):
    def __init__(self):
        super().__init__("uav_fleet_controller")

        self.mode = "standby"
        self.mode_start_time = time.time()

        sx, sy, sz = HELIPAD_SPAWN
        self.st = {
            "x": sx,
            "y": sy,
            "z": sz,
            "yaw": 0.7854,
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

        self.cmd_pub = self.create_publisher(Twist, "/uav_1/cmd_vel", 10)
        self.enable_pub = self.create_publisher(Bool, "/uav_1/enable", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/uav_1/world_pose", 10)
        self.fleet_state_pub = self.create_publisher(String, "/uav_fleet/state", 10)

        self.odom_sub = self.create_subscription(
            Odometry, "/uav_1/odom", self.on_odom, 10
        )
        self.cmd_sub = self.create_subscription(
            String, "/uav_fleet/command", self.on_command, 10
        )
        self.ppo_target_sub = self.create_subscription(
            String, "/uav_fleet/ppo_targets", self.on_ppo_targets, 10
        )

        self.control_timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            "Single-UAV Aerial BS Controller ready at Emergency Helipad (-106, -106) [Wireless (-150, -150)]."
        )

    def on_odom(self, msg: Odometry):
        sx, sy, sz = HELIPAD_SPAWN
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oz = msg.pose.pose.position.z

        if self.st["odom_is_relative"] is None:
            dist_from_origin = math.hypot(ox, oy)
            dist_from_spawn = math.hypot(ox - sx, oy - sy)
            # Guard against initial (0,0,0) odom frame before Gazebo physics steps
            if dist_from_spawn < 5.0:
                self.st["odom_is_relative"] = False
            elif dist_from_origin > 0.25:
                self.st["odom_is_relative"] = dist_from_origin < dist_from_spawn
            else:
                return

        if self.st["odom_is_relative"]:
            self.st["x"] = sx + ox
            self.st["y"] = sy + oy
            self.st["z"] = max(0.32, sz + oz)
        else:
            self.st["x"] = ox
            self.st["y"] = oy
            self.st["z"] = max(0.32, oz)

        q = msg.pose.pose.orientation
        self.st["yaw"] = quat_to_yaw(q.x, q.y, q.z, q.w)
        self.st["vx"] = msg.twist.twist.linear.x
        self.st["vy"] = msg.twist.twist.linear.y
        self.st["vz"] = msg.twist.twist.linear.z
        self.st["odom_received"] = True

    def on_ppo_targets(self, msg: String):
        try:
            data = json.loads(msg.data)
            tgt = data.get("targets", {}).get("uav_1")
            if tgt and "x" in tgt and "y" in tgt:
                nx = max(-96.0, min(96.0, float(tgt["x"])))
                ny = max(-96.0, min(96.0, float(tgt["y"])))
                nz = max(10.0, min(20.0, float(tgt.get("z", CRUISE_ALT_GZ))))
                prev = self.st["ppo_target"]
                if prev is None:
                    self.st["ppo_target"] = (nx, ny, nz)
                else:
                    # Smooth 2 Hz target updates to prevent sudden quadrotor jerks
                    a = 0.40
                    self.st["ppo_target"] = (
                        a * nx + (1.0 - a) * prev[0],
                        a * ny + (1.0 - a) * prev[1],
                        a * nz + (1.0 - a) * prev[2],
                    )
        except Exception:
            pass

    def on_command(self, msg: String):
        try:
            data = json.loads(msg.data)
            cmd_mode = str(data.get("mode", "")).lower().strip()
            if cmd_mode == "optimal":
                cmd_mode = "spor"
            if cmd_mode in VALID_MODES:
                self.mode = cmd_mode
                self.mode_start_time = time.time()
                self.st["ppo_target"] = None
                self.get_logger().info(f"Switched UAV flight/DRL mode -> {self.mode}")

                if cmd_mode == "takeoff":
                    sx, sy, _ = HELIPAD_SPAWN
                    if self.st["z"] < 2.0:
                        self.st["target_x"] = sx
                        self.st["target_y"] = sy
                    else:
                        self.st["target_x"] = self.st["x"]
                        self.st["target_y"] = self.st["y"]
                    self.st["target_z"] = CRUISE_ALT_GZ
                elif cmd_mode == "hover":
                    self.st["target_x"] = self.st["x"]
                    self.st["target_y"] = self.st["y"]
                    self.st["target_z"] = CRUISE_ALT_GZ if self.st["z"] < 2.0 else self.st["z"]

            if "wx" in data and "wy" in data:
                # Wireless [0..5000] click coordinates from Web Dashboard (1:25 scale)
                wx = max(100.0, min(4900.0, float(data["wx"])))
                wy = max(100.0, min(4900.0, float(data["wy"])))
                wh = max(50.0, min(100.0, float(data.get("wh", 85.0))))
                gx = (wx / 25.0) - 100.0
                gy = (wy / 25.0) - 100.0
                gz = wh / 5.0
                self.st["manual_target"] = (gx, gy, gz)
                self.mode = "manual"
                self.get_logger().info(f"Manual target -> Wireless ({wx:.0f}, {wy:.0f}, H={wh:.0f}m)")
            elif "x" in data and "y" in data:
                tx = float(data["x"])
                ty = float(data["y"])
                tz = float(data.get("z", CRUISE_ALT_GZ))
                self.st["manual_target"] = (tx, ty, tz)
                self.mode = "manual"
        except Exception as exc:
            self.get_logger().warning(f"Invalid command JSON: {exc}")

    def compute_target(self, elapsed: float):
        sx, sy, sz = HELIPAD_SPAWN
        if self.mode == "standby":
            return (sx, sy, sz)
        if self.mode == "takeoff":
            return (self.st["target_x"], self.st["target_y"], CRUISE_ALT_GZ)
        if self.mode == "hover":
            return (self.st["target_x"], self.st["target_y"], self.st["target_z"])
        if self.mode in ("land", "vehicle_direct"):
            horiz_dist = math.hypot(self.st["x"] - sx, self.st["y"] - sy)
            if horiz_dist > 2.0 and self.st["z"] > 3.5:
                return (sx, sy, max(self.st["z"], 12.0))
            return (sx, sy, sz)
        if self.mode in DRL_MODES:
            if self.st["z"] < 8.5:
                if self.st["z"] < 2.0:
                    return (sx, sy, CRUISE_ALT_GZ)
                return (self.st["x"], self.st["y"], CRUISE_ALT_GZ)
            if self.mode == "fp":
                return (sx, sy, CRUISE_ALT_GZ)
            if self.st["ppo_target"] is not None:
                return self.st["ppo_target"]
            return (0.0, 0.0, 18.0)
        if self.mode == "manual" and self.st["manual_target"] is not None:
            if self.st["z"] < 7.0:
                return (self.st["x"], self.st["y"], CRUISE_ALT_GZ)
            return self.st["manual_target"]

        # Patrol over central disaster zone
        if self.st["z"] < 8.5:
            return (self.st["x"], self.st["y"], 16.5)
        ang = elapsed * 0.16
        tx = 38.0 * math.cos(ang)
        ty = 34.0 * math.sin(2.0 * ang) * 0.65 + 22.0 * math.sin(ang) * 0.5
        tz = 17.0 + 2.0 * math.sin(ang * 0.7)
        return (tx, ty, tz)

    def control_loop(self):
        elapsed = time.time() - self.mode_start_time
        dt = 0.05
        sx, sy, sz = HELIPAD_SPAWN
        tx, ty, tz = self.compute_target(elapsed)
        self.st["target_x"], self.st["target_y"], self.st["target_z"] = tx, ty, tz

        horiz_to_pad = math.hypot(self.st["x"] - sx, self.st["y"] - sy)
        is_landed = (self.mode == "standby") or (
            self.mode in ("land", "vehicle_direct") and self.st["z"] <= 0.50 and horiz_to_pad <= 2.0
        )

        en_msg = Bool()
        if is_landed:
            en_msg.data = False
            self.enable_pub.publish(en_msg)
            self.st["motors_enabled"] = False
            self.st["vx"] = self.st["vy"] = self.st["vz"] = 0.0
            if not self.st["odom_received"]:
                self.st["z"] = sz
        else:
            en_msg.data = True
            self.enable_pub.publish(en_msg)
            self.st["motors_enabled"] = True

            ex = tx - self.st["x"]
            ey = ty - self.st["y"]
            ez = tz - self.st["z"]

            kp_xy = 0.65
            kp_z = 1.10
            max_vxy = 2.5
            max_vz = 2.0 if self.mode not in ("land", "vehicle_direct") else 1.8

            if self.st["z"] < 5.0 and self.mode not in ("land", "vehicle_direct"):
                vx_w = max(-0.8, min(0.8, kp_xy * ex * 0.3))
                vy_w = max(-0.8, min(0.8, kp_xy * ey * 0.3))
            else:
                vx_w = max(-max_vxy, min(max_vxy, kp_xy * ex))
                vy_w = max(-max_vxy, min(max_vxy, kp_xy * ey))

            if self.mode in ("land", "vehicle_direct") and self.st["z"] < 2.5:
                vz_w = max(-0.85, min(0.5, kp_z * ez))
            else:
                vz_w = max(-max_vz, min(max_vz, kp_z * ez))

            if not self.st["odom_received"]:
                self.st["x"] += vx_w * dt
                self.st["y"] += vy_w * dt
                self.st["z"] = max(sz, self.st["z"] + vz_w * dt)
                self.st["vx"], self.st["vy"], self.st["vz"] = vx_w, vy_w, vz_w

            yaw = self.st["yaw"]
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
            self.cmd_pub.publish(cmd)

        pose_msg = PoseStamped()
        pose_msg.header.frame_id = "world"
        pose_msg.pose.position.x = float(self.st["x"])
        pose_msg.pose.position.y = float(self.st["y"])
        pose_msg.pose.position.z = float(self.st["z"])
        self.pose_pub.publish(pose_msg)

        wx = max(-1000.0, min(6000.0, (self.st["x"] + 100.0) * 25.0))
        wy = max(-1000.0, min(6000.0, (self.st["y"] + 100.0) * 25.0))
        wh = max(5.0, min(200.0, self.st["z"] * 5.0))

        summary = {
            "mode": self.mode,
            "uavs": {
                "uav_1": {
                    "x": round(self.st["x"], 2),
                    "y": round(self.st["y"], 2),
                    "z": round(self.st["z"], 2),
                    "wx": round(wx, 1),
                    "wy": round(wy, 1),
                    "wh": round(wh, 1),
                    "vx": round(self.st["vx"], 2),
                    "vy": round(self.st["vy"], 2),
                    "vz": round(self.st["vz"], 2),
                    "target_x": round(tx, 2),
                    "target_y": round(ty, 2),
                    "target_z": round(tz, 2),
                    "odom_active": self.st["odom_received"],
                    "motors_enabled": self.st["motors_enabled"],
                }
            },
        }
        state_msg = String()
        state_msg.data = json.dumps(summary)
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
