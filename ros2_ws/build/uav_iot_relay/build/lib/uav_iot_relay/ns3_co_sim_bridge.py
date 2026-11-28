#!/usr/bin/env python3
"""
ROS 2 <-> NS-3 Closed-Loop Co-Simulation Bridge Node
Synchronizes 3D UAV positions from Gazebo/ROS 2 with the C++ NS-3 wireless simulator
(uav_iot_ns3_server) over UDP and publishes real-time network metrics and relayed packets.
"""

import json
import random
import socket
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, ColorRGBA
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


IOT_POSITIONS = {
    "iot_01": (-48.0, 38.0, 1.2),
    "iot_02": (-25.0, 38.0, 1.2),
    "iot_03": (-48.0, 15.0, 1.2),
    "iot_04": (-25.0, 15.0, 1.2),
    "iot_05": (25.0, 38.0, 1.2),
    "iot_06": (48.0, 38.0, 1.2),
    "iot_07": (25.0, 15.0, 1.2),
    "iot_08": (48.0, 15.0, 1.2),
    "iot_09": (-18.0, -4.0, 1.2),
    "iot_10": (18.0, -4.0, 1.2),
    "iot_11": (-18.0, -23.0, 1.2),
    "iot_12": (18.0, -23.0, 1.2),
}

BASE_STATION_POS = (0.0, -52.0, 11.0)


class NS3CoSimBridge(Node):
    def __init__(self):
        super().__init__("ns3_co_sim_bridge")

        self.declare_parameter("ns3_host", "127.0.0.1")
        self.declare_parameter("ns3_port", 9999)
        self.ns3_host = self.get_parameter("ns3_host").value
        self.ns3_port = int(self.get_parameter("ns3_port").value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.15)

        self.uav_poses = {
            "uav_1": {"x": -36.5, "y": 26.5, "z": 14.0, "vx": 0.0, "vy": 0.0, "vz": 0.0},
            "uav_2": {"x": 36.5, "y": 26.5, "z": 15.0, "vx": 0.0, "vy": 0.0, "vz": 0.0},
            "uav_3": {"x": 0.0, "y": -13.5, "z": 12.5, "vx": 0.0, "vy": 0.0, "vz": 0.0},
        }
        self.flight_mode = "patrol"
        self.latest_iot_data = {}
        self.total_packets_sent = 0
        self.total_packets_relayed = 0
        self.total_packets_dropped = 0
        self.recent_relayed_logs = []

        self.fleet_sub = self.create_subscription(
            String, "/uav_fleet/state", self.on_fleet_state, 10
        )
        self.iot_sub = self.create_subscription(
            String, "/iot/telemetry", self.on_iot_telemetry, 10
        )

        self.net_state_pub = self.create_publisher(
            String, "/ns3/network_state", 10
        )
        self.bs_rx_pub = self.create_publisher(
            String, "/ground_station/relayed_packets", 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, "/rviz/network_markers", 10
        )

        self.timer = self.create_timer(0.15, self.step_ns3)  # ~6.7 Hz co-simulation
        self.get_logger().info(
            f"NS-3 Co-Simulation Bridge connected to {self.ns3_host}:{self.ns3_port}"
        )

    def on_fleet_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.flight_mode = data.get("mode", "patrol")
            for uid, udata in data.get("uavs", {}).items():
                if uid in self.uav_poses:
                    self.uav_poses[uid].update(udata)
        except Exception:
            pass

    def on_iot_telemetry(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.latest_iot_data = data.get("stations", {})
        except Exception:
            pass

    def step_ns3(self):
        u1 = self.uav_poses["uav_1"]
        u2 = self.uav_poses["uav_2"]
        u3 = self.uav_poses["uav_3"]

        cmd = (
            f"POS {u1['x']:.2f} {u1['y']:.2f} {u1['z']:.2f} "
            f"{u2['x']:.2f} {u2['y']:.2f} {u2['z']:.2f} "
            f"{u3['x']:.2f} {u3['y']:.2f} {u3['z']:.2f}"
        )

        try:
            self.sock.sendto(cmd.encode("utf-8"), (self.ns3_host, self.ns3_port))
            raw, _ = self.sock.recvfrom(16384)
            ns3_res = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            self.get_logger().warning(
                f"Waiting for NS-3 server on {self.ns3_host}:{self.ns3_port}: {exc}",
                throttle_duration_sec=5.0,
            )
            return

        # Simulate packet relay decisions using NS-3 link PDR
        for link in ns3_res.get("iot_links", []):
            sid = link["id"]
            pdr_prob = link["pdr_pct"] / 100.0
            self.total_packets_sent += 1

            sensor_info = self.latest_iot_data.get(sid, {})
            if random.random() <= pdr_prob:
                self.total_packets_relayed += 1
                status = "DELIVERED"
            else:
                self.total_packets_dropped += 1
                status = "DROPPED"

            link["temperature_c"] = sensor_info.get("temperature_c", 27.0)
            link["humidity_pct"] = sensor_info.get("humidity_pct", 65.0)
            link["soil_moisture_pct"] = sensor_info.get("soil_moisture_pct", 50.0)
            link["battery_pct"] = sensor_info.get("battery_pct", 95.0)
            link["sensor_type"] = sensor_info.get("sensor_type", "IoT Sensor")
            link["zone"] = sensor_info.get("zone", "Valley")
            link["last_status"] = status

            if self.total_packets_sent % 4 == 0:
                log_entry = {
                    "time": time.strftime("%H:%M:%S"),
                    "iot_id": sid,
                    "relay_uav": link["uav"],
                    "rssi_dbm": link["rssi_dbm"],
                    "snr_db": link["snr_db"],
                    "tput_kbps": link["tput_kbps"],
                    "delay_ms": link["delay_ms"],
                    "temp_c": link["temperature_c"],
                    "humidity_pct": link["humidity_pct"],
                    "status": status,
                }
                self.recent_relayed_logs.insert(0, log_entry)
                self.recent_relayed_logs = self.recent_relayed_logs[:25]

                rx_msg = String()
                rx_msg.data = json.dumps(log_entry)
                self.bs_rx_pub.publish(rx_msg)

        ns3_res["flight_mode"] = self.flight_mode
        ns3_res["uav_poses"] = self.uav_poses
        ns3_res["counters"] = {
            "sent": self.total_packets_sent,
            "relayed": self.total_packets_relayed,
            "dropped": self.total_packets_dropped,
            "delivery_rate_pct": round(
                100.0 * self.total_packets_relayed / max(1, self.total_packets_sent),
                2,
            ),
        }
        ns3_res["recent_logs"] = self.recent_relayed_logs[:12]

        out_msg = String()
        out_msg.data = json.dumps(ns3_res)
        self.net_state_pub.publish(out_msg)

        self.publish_rviz_markers(ns3_res)

    def publish_rviz_markers(self, ns3_res: dict):
        ma = MarkerArray()
        line_marker = Marker()
        line_marker.header.frame_id = "world"
        line_marker.ns = "wireless_links"
        line_marker.id = 1
        line_marker.type = Marker.LINE_LIST
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.25

        for link in ns3_res.get("iot_links", []):
            sid = link["id"]
            uid = link["uav"]
            if sid in IOT_POSITIONS and uid in self.uav_poses:
                ix, iy, iz = IOT_POSITIONS[sid]
                u = self.uav_poses[uid]
                p1 = Point(x=float(ix), y=float(iy), z=float(iz))
                p2 = Point(x=float(u["x"]), y=float(u["y"]), z=float(u["z"]))
                line_marker.points.extend([p1, p2])
                c = ColorRGBA(r=0.1, g=0.95, b=0.45, a=0.85)
                line_marker.colors.extend([c, c])

        for uid, u in self.uav_poses.items():
            p1 = Point(x=float(u["x"]), y=float(u["y"]), z=float(u["z"]))
            p2 = Point(
                x=float(BASE_STATION_POS[0]),
                y=float(BASE_STATION_POS[1]),
                z=float(BASE_STATION_POS[2]),
            )
            line_marker.points.extend([p1, p2])
            c = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.95)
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
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
