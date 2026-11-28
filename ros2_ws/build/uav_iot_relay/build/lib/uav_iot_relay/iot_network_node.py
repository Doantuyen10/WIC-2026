#!/usr/bin/env python3
"""
ROS 2 Node: Ground IoT Sensor Network (12 Stations across 3 Clusters)
Publishes real-time environmental telemetry for iot_01 .. iot_12.
"""

import json
import math
import random
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


IOT_STATIONS = {
    # Cluster 1 (North-West Zone A - Agriculture Valley)
    "iot_01": {"x": -48.0, "y": 38.0, "z": 1.2, "cluster": 1, "zone": "Zone A (NW)", "type": "Soil & Crop Sensor"},
    "iot_02": {"x": -25.0, "y": 38.0, "z": 1.2, "cluster": 1, "zone": "Zone A (NW)", "type": "Micro-Climate Station"},
    "iot_03": {"x": -48.0, "y": 15.0, "z": 1.2, "cluster": 1, "zone": "Zone A (NW)", "type": "Irrigation Flow Node"},
    "iot_04": {"x": -25.0, "y": 15.0, "z": 1.2, "cluster": 1, "zone": "Zone A (NW)", "type": "Leaf Wetness Sensor"},
    # Cluster 2 (North-East Zone B - Orchard & Forestry)
    "iot_05": {"x": 25.0, "y": 38.0, "z": 1.2, "cluster": 2, "zone": "Zone B (NE)", "type": "Fire/Smoke Detector"},
    "iot_06": {"x": 48.0, "y": 38.0, "z": 1.2, "cluster": 2, "zone": "Zone B (NE)", "type": "CO2 & Air Quality"},
    "iot_07": {"x": 25.0, "y": 15.0, "z": 1.2, "cluster": 2, "zone": "Zone B (NE)", "type": "Solar & UV Station"},
    "iot_08": {"x": 48.0, "y": 15.0, "z": 1.2, "cluster": 2, "zone": "Zone B (NE)", "type": "Wind & Rain Gauge"},
    # Cluster 3 (Central-South Zone C - Hydrological & Canal Monitoring)
    "iot_09": {"x": -18.0, "y": -4.0, "z": 1.2, "cluster": 3, "zone": "Zone C (South)", "type": "Water Level Sensor"},
    "iot_10": {"x": 18.0, "y": -4.0, "z": 1.2, "cluster": 3, "zone": "Zone C (South)", "type": "pH & Turbidity Node"},
    "iot_11": {"x": -18.0, "y": -23.0, "z": 1.2, "cluster": 3, "zone": "Zone C (South)", "type": "Canal Gate Telemetry"},
    "iot_12": {"x": 18.0, "y": -23.0, "z": 1.2, "cluster": 3, "zone": "Zone C (South)", "type": "Flood Warning Node"},
}


class IoTNetworkNode(Node):
    def __init__(self):
        super().__init__("iot_network_node")

        self.agg_pub = self.create_publisher(String, "/iot/telemetry", 10)
        self.station_pubs = {}
        self.seq_counters = {}
        self.battery_levels = {}

        for idx, (sid, meta) in enumerate(IOT_STATIONS.items()):
            self.station_pubs[sid] = self.create_publisher(
                String, f"/iot/{sid}/data", 10
            )
            self.seq_counters[sid] = 0
            self.battery_levels[sid] = round(98.0 - (idx * 0.6), 2)

        self.start_time = time.time()
        self.timer = self.create_timer(0.5, self.publish_telemetry)
        self.get_logger().info(
            "Started 12 Ground IoT Stations (iot_01 .. iot_12) across 3 Clusters."
        )

    def publish_telemetry(self):
        elapsed = time.time() - self.start_time
        all_packets = {}

        for idx, (sid, meta) in enumerate(IOT_STATIONS.items()):
            self.seq_counters[sid] += 1
            self.battery_levels[sid] = max(
                15.0, round(self.battery_levels[sid] - 0.0005, 3)
            )

            phase = elapsed * 0.25 + idx * 0.55
            temp_c = round(26.5 + 3.2 * math.sin(phase) + random.gauss(0.0, 0.15), 2)
            humidity_pct = round(
                64.0 + 10.0 * math.cos(phase * 0.8) + random.gauss(0.0, 0.4), 1
            )
            soil_moisture = round(
                48.0 + 12.0 * math.sin(phase * 0.5 + idx) + random.gauss(0.0, 0.3), 1
            )

            pkt = {
                "station_id": sid,
                "seq": self.seq_counters[sid],
                "cluster": meta["cluster"],
                "zone": meta["zone"],
                "sensor_type": meta["type"],
                "x": meta["x"],
                "y": meta["y"],
                "z": meta["z"],
                "temperature_c": temp_c,
                "humidity_pct": humidity_pct,
                "soil_moisture_pct": soil_moisture,
                "battery_pct": round(self.battery_levels[sid], 1),
                "payload_bytes": 512,
                "timestamp": round(time.time(), 2),
            }
            all_packets[sid] = pkt

            msg = String()
            msg.data = json.dumps(pkt)
            self.station_pubs[sid].publish(msg)

        agg_msg = String()
        agg_msg.data = json.dumps(
            {"timestamp": round(time.time(), 2), "stations": all_packets}
        )
        self.agg_pub.publish(agg_msg)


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
