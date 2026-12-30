#!/usr/bin/env python3
"""
ROS 2 <-> 5G-LENA Closed-Loop Emergency OFDMA Co-Simulation Bridge (`ns3_co_sim_bridge`)
Synchronizes Gazebo 3D UAV pose, Maxwell-Boltzmann mobile users, Poisson service demands,
and SB3 SPOR decisions with C++ 5G-LENA (`uav_iot_5glena_server`) over UDP 9998.
"""

from concurrent.futures import ThreadPoolExecutor
import json
import os
import socket
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


DRL_MODES = ("spor",)


class NS3CoSimBridge(Node):
    def __init__(self):
        super().__init__("ns3_co_sim_bridge")

        self.declare_parameter("lena_host", os.environ.get("LENA_HOST", "127.0.0.1"))
        self.declare_parameter("lena_port", int(os.environ.get("LENA_PORT", "9998")))
        self.declare_parameter("lena_shadow_port", int(os.environ.get("LENA_SHADOW_PORT", "0")))

        self.lena_host = str(self.get_parameter("lena_host").value or "127.0.0.1")
        self.lena_port = int(self.get_parameter("lena_port").value)
        self.lena_shadow_port = int(self.get_parameter("lena_shadow_port").value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(2.0)
        self.shadow_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.shadow_sock.settimeout(0.8)
        self.rpc_pool = ThreadPoolExecutor(max_workers=2)
        self.step_seq = 0

        self.uav_pose = {
            "x": -106.0,
            "y": -106.0,
            "z": 0.34,
            "wx": -150.0,
            "wy": -150.0,
            "wh": 75.0,
            "motors_enabled": False,
        }
        self.flight_mode = "standby"
        self.latest_users = []
        self.demand_prob = 0.5
        self.mobility_enabled = True
        self.latest_alloc = None

        self.total_demands_seen = 0
        self.total_demands_served = 0
        self.recent_logs = []

        self.fleet_sub = self.create_subscription(
            String, "/uav_fleet/state", self.on_fleet_state, 10
        )
        self.iot_sub = self.create_subscription(
            String, "/iot/telemetry", self.on_iot_telemetry, 10
        )
        self.alloc_sub = self.create_subscription(
            String, "/uav_fleet/resource_alloc", self.on_resource_alloc, 10
        )
        self.cfg_sub = self.create_subscription(
            String, "/emergency/config", self.on_config, 10
        )

        self.net_state_pub = self.create_publisher(String, "/ns3/network_state", 10)
        self.bs_rx_pub = self.create_publisher(String, "/ground_station/relayed_packets", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/rviz/network_markers", 10)

        self.timer = self.create_timer(0.15, self.step_ns3)  # ~6.7 Hz
        shadow_note = (
            f", shadow_veh={self.lena_host}:{self.lena_shadow_port}"
            if self.lena_shadow_port > 0
            else ""
        )
        self.get_logger().info(
            f"5G-LENA Split-UE Co-Sim Bridge connected to {self.lena_host}:{self.lena_port}{shadow_note}"
        )

    def on_fleet_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.flight_mode = data.get("mode", self.flight_mode)
            u1 = data.get("uavs", {}).get("uav_1")
            if u1:
                self.uav_pose.update(u1)
        except Exception:
            pass

    def on_iot_telemetry(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.latest_users = data.get("users", self.latest_users)
            self.demand_prob = float(data.get("demand_prob", self.demand_prob))
            self.mobility_enabled = bool(data.get("mobility_enabled", self.mobility_enabled))
        except Exception:
            pass

    def on_resource_alloc(self, msg: String):
        try:
            self.latest_alloc = json.loads(msg.data)
        except Exception:
            pass

    def on_config(self, msg: String):
        try:
            cfg = json.loads(msg.data)
            if "lena_host" in cfg and str(cfg["lena_host"]).strip():
                self.lena_host = str(cfg["lena_host"]).strip()
            if "lena_port" in cfg:
                self.lena_port = max(1, min(65535, int(cfg["lena_port"])))
        except Exception:
            pass

    def _rpc_lena(
        self,
        sock: socket.socket,
        host: str,
        port: int,
        payload: dict,
        expected_step_id: int,
    ):
        raw_req = json.dumps(payload).encode("utf-8")
        t0 = time.perf_counter()
        sock.sendto(raw_req, (host, port))
        last_res = {}
        for _ in range(3):
            raw_res, _ = sock.recvfrom(65535)
            res = json.loads(raw_res.decode("utf-8"))
            last_res = res
            if "req_step_id" not in res or int(res["req_step_id"]) == expected_step_id:
                break
        rtt_ms = (time.perf_counter() - t0) * 1000.0
        return last_res, rtt_ms

    def step_ns3(self):
        if not self.latest_users:
            return

        wx = float(self.uav_pose.get("wx", (self.uav_pose["x"] + 100.0) * 25.0))
        wy = float(self.uav_pose.get("wy", (self.uav_pose["y"] + 100.0) * 25.0))
        wh = float(self.uav_pose.get("wh", max(5.0, self.uav_pose["z"] * 5.0)))

        flat_xy = []
        demands = []
        role_map = {}
        for u in self.latest_users:
            flat_xy.extend([float(u["x"]), float(u["y"])])
            demands.append(int(u["demand"]))
            role_map[u["id"]] = u.get("role", "Emergency User")

        n_u = len(self.latest_users)
        self.step_seq += 1
        step_id = self.step_seq
        req_payload = {
            "step_id": step_id,
            "uav": [round(wx, 2), round(wy, 2), round(wh, 2)],
            "users": [round(v, 2) for v in flat_xy],
            "demands": demands,
        }
        if self.flight_mode == "vehicle_direct":
            req_payload["direct_vehicle"] = True

        if (
            self.flight_mode in DRL_MODES
            and self.latest_alloc
            and len(self.latest_alloc.get("assoc", [])) == n_u
        ):
            req_payload["assoc"] = self.latest_alloc["assoc"]
            req_payload["bw"] = self.latest_alloc["bw"]

        shadow_vehicle = None
        if self.lena_shadow_port > 0 and self.flight_mode != "vehicle_direct":
            shadow_req = {
                "step_id": step_id,
                "direct_vehicle": True,
                "uav": [-150.0, -150.0, 1.7],
                "users": req_payload["users"],
                "demands": req_payload["demands"],
            }
            fut_primary = self.rpc_pool.submit(
                self._rpc_lena, self.sock, self.lena_host, self.lena_port, req_payload, step_id
            )
            fut_shadow = self.rpc_pool.submit(
                self._rpc_lena,
                self.shadow_sock,
                self.lena_host,
                self.lena_shadow_port,
                shadow_req,
                step_id,
            )
            try:
                ns3_res, rtt_ms = fut_primary.result()
            except Exception as exc:
                self.get_logger().warning(
                    f"Waiting for 5G-LENA server on {self.lena_host}:{self.lena_port}: {exc}",
                    throttle_duration_sec=5.0,
                )
                return
            try:
                sh_res, sh_rtt_ms = fut_shadow.result()
                sh_sum = sh_res.get("summary", {})
                pr_sum = ns3_res.get("summary", {})
                shadow_vehicle = {
                    "enabled": True,
                    "host": self.lena_host,
                    "port": self.lena_shadow_port,
                    "step_id": int(sh_res.get("req_step_id", step_id)),
                    "rtt_ms": round(sh_rtt_ms, 1),
                    "compute_ms": round(float(sh_res.get("compute_ms", 0.0)), 1),
                    "service_ratio_pct": round(float(sh_sum.get("service_ratio_pct", 0.0)), 2),
                    "total_rate_mbps": round(float(sh_sum.get("total_rate_mbps", 0.0)), 2),
                    "served_count": int(sh_sum.get("served_count", 0)),
                    "demanding_count": int(sh_sum.get("demanding_count", 0)),
                    "avg_snr_db": round(float(sh_sum.get("avg_snr_db", 0.0)), 2),
                    "avg_delay_ms": round(float(sh_sum.get("avg_delay_ms", 0.0)), 2),
                    "avg_service_dist_m": round(float(sh_sum.get("avg_service_dist_m", 0.0)), 1),
                    "gain_service_ratio_pct_pts": round(
                        float(pr_sum.get("service_ratio_pct", 0.0))
                        - float(sh_sum.get("service_ratio_pct", 0.0)),
                        2,
                    ),
                    "gain_rate_mbps": round(
                        float(pr_sum.get("total_rate_mbps", 0.0))
                        - float(sh_sum.get("total_rate_mbps", 0.0)),
                        2,
                    ),
                }
            except Exception:
                shadow_vehicle = None
        else:
            try:
                ns3_res, rtt_ms = self._rpc_lena(
                    self.sock, self.lena_host, self.lena_port, req_payload, step_id
                )
            except Exception as exc:
                self.get_logger().warning(
                    f"Waiting for 5G-LENA server on {self.lena_host}:{self.lena_port}: {exc}",
                    throttle_duration_sec=5.0,
                )
                return

        users_res = ns3_res.get("users", [])
        for idx, u in enumerate(users_res):
            u["role"] = role_map.get(u["id"], "Emergency User")
            if u.get("demand") == 1:
                self.total_demands_seen += 1
                if u.get("served") == 1:
                    self.total_demands_served += 1

            if ns3_res.get("step", 0) % 5 == 0 and u.get("demand") == 1 and idx % 5 == 0:
                status = "SERVED" if u.get("served") == 1 else "UNSERVED"
                entry = {
                    "time": time.strftime("%H:%M:%S"),
                    "user_id": u["id"],
                    "role": u["role"],
                    "slice": u.get("slice", "eMBB"),
                    "fidelity": u.get("fidelity", "BG"),
                    "cqi": int(u.get("cqi", 1)),
                    "modulation": u.get("modulation", "QPSK"),
                    "snr_db": round(float(u["snr_db"]), 1),
                    "bw_mhz": round(float(u["bw_mhz"]), 2),
                    "rate_mbps": round(float(u["rate_mbps"]), 2),
                    "dist_m": round(float(u["horiz_dist_m"]), 1),
                    "status": status,
                }
                self.recent_logs.insert(0, entry)
                self.recent_logs = self.recent_logs[:25]

                rx_msg = String()
                rx_msg.data = json.dumps(entry)
                self.bs_rx_pub.publish(rx_msg)

        ns3_res["flight_mode"] = self.flight_mode
        ns3_res["uav_poses"] = {"uav_1": self.uav_pose}
        ns3_res["scenario"] = {
            "num_users": n_u,
            "demand_prob": self.demand_prob,
            "mobility_enabled": self.mobility_enabled,
        }
        ns3_res["counters"] = {
            "sent": self.total_demands_seen,
            "relayed": self.total_demands_served,
            "dropped": self.total_demands_seen - self.total_demands_served,
        }
        ns3_res["recent_logs"] = self.recent_logs[:14]
        ns3_res["lena_meta"] = {
            "host": self.lena_host,
            "port": self.lena_port,
            "rtt_ms": round(rtt_ms, 1),
            "connected": True,
            "shadow_port": self.lena_shadow_port if self.lena_shadow_port > 0 else None,
        }
        if shadow_vehicle is not None:
            ns3_res["shadow_vehicle"] = shadow_vehicle

        out_msg = String()
        out_msg.data = json.dumps(ns3_res)
        self.net_state_pub.publish(out_msg)
        self.publish_rviz_markers(ns3_res)

    def publish_rviz_markers(self, ns3_res: dict):
        ma = MarkerArray()
        line_marker = Marker()
        line_marker.header.frame_id = "world"
        line_marker.ns = "ofdma_links"
        line_marker.id = 1
        line_marker.type = Marker.LINE_LIST
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.22

        if self.flight_mode == "vehicle_direct":
            p_uav = Point(x=-116.0, y=-116.0, z=8.0)
        else:
            ux = float(self.uav_pose["x"])
            uy = float(self.uav_pose["y"])
            uz = float(self.uav_pose["z"])
            p_uav = Point(x=ux, y=uy, z=uz)

        for u in ns3_res.get("users", []):
            if u.get("served") == 1:
                gx = (float(u["x"]) / 25.0) - 100.0
                gy = (float(u["y"]) / 25.0) - 100.0
                p_usr = Point(x=gx, y=gy, z=0.5)
                line_marker.points.extend([p_uav, p_usr])
                c = ColorRGBA(r=0.1, g=0.92, b=0.42, a=0.85)
                line_marker.colors.extend([c, c])

        ma.markers.append(line_marker)
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = NS3CoSimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.rpc_pool.shutdown(wait=False)
        node.shadow_sock.close()
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
