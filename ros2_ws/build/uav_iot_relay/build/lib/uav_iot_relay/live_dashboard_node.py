#!/usr/bin/env python3
"""
ROS 2 Node: Live Emergency Communication Web Dashboard Server (`http://localhost:8080`)
Streams real-time Gazebo + ROS 2 + NS-3 + SB3 state, benchmark evaluation results,
and forwards interactive flight/algorithm commands (`/uav_fleet/command`) and
scenario parameters (`/emergency/config`: user count J, Poisson P_i, mobility).
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def _detect_project_dir() -> str:
    env_dir = os.environ.get("PBL3_PROJECT_DIR")
    if env_dir and os.path.isdir(env_dir):
        return env_dir
    for parent in Path(__file__).resolve().parents:
        if (parent / "web_dashboard").is_dir() and (parent / "ppo").is_dir():
            return str(parent)
    return "/home/minh/Documents/PBL3_LTM3/PBL3"


PROJECT_DIR = _detect_project_dir()
DASHBOARD_DIR = os.path.join(PROJECT_DIR, "web_dashboard")
DASHBOARD_HTML_PATH = os.path.join(DASHBOARD_DIR, "index.html")
AERIAL_PNG_PATH = os.path.join(DASHBOARD_DIR, "valley_aerial.png")
EVAL_JSON_PATH = os.path.join(PROJECT_DIR, "ppo", "results", "evaluation.json")


class LiveDashboardNode(Node):
    def __init__(self):
        super().__init__("live_dashboard_node")
        self.declare_parameter("port", 8080)
        self.port = int(self.get_parameter("port").value)

        self.latest_state_json = "{}"
        self.latest_ppo_data = None
        self.state_lock = threading.Lock()

        self.net_sub = self.create_subscription(
            String, "/ns3/network_state", self.on_net_state, 10
        )
        self.ppo_sub = self.create_subscription(
            String, "/ppo/metrics", self.on_ppo_metrics, 10
        )
        self.cmd_pub = self.create_publisher(String, "/uav_fleet/command", 10)
        self.cfg_pub = self.create_publisher(String, "/emergency/config", 10)

        self.http_thread = threading.Thread(target=self.run_http_server, daemon=True)
        self.http_thread.start()
        self.get_logger().info(
            f"Live Post-Disaster Emergency Dashboard running at http://localhost:{self.port}"
        )

    def on_net_state(self, msg: String):
        with self.state_lock:
            self.latest_state_json = msg.data

    def on_ppo_metrics(self, msg: String):
        try:
            parsed = json.loads(msg.data)
            with self.state_lock:
                self.latest_ppo_data = parsed
        except Exception:
            pass

    def publish_command(self, cmd_dict: dict):
        msg = String()
        msg.data = json.dumps(cmd_dict)
        self.cmd_pub.publish(msg)

    def publish_config(self, cfg_dict: dict):
        msg = String()
        msg.data = json.dumps(cfg_dict)
        self.cfg_pub.publish(msg)

    def run_http_server(self):
        node_ref = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def do_GET(self):
                if self.path == "/" or self.path.startswith("/index.html"):
                    try:
                        with open(DASHBOARD_HTML_PATH, "rb") as f:
                            content = f.read()
                        self.send_response(200)
                        self.send_header("Content-Type", "text/html; charset=utf-8")
                        self.send_header("Content-Length", str(len(content)))
                        self.end_headers()
                        self.wfile.write(content)
                    except Exception as exc:
                        self.send_error(500, str(exc))
                elif self.path.startswith("/valley_aerial.png"):
                    try:
                        with open(AERIAL_PNG_PATH, "rb") as f:
                            content = f.read()
                        self.send_response(200)
                        self.send_header("Content-Type", "image/png")
                        self.send_header("Cache-Control", "no-cache")
                        self.send_header("Content-Length", str(len(content)))
                        self.end_headers()
                        self.wfile.write(content)
                    except Exception as exc:
                        self.send_error(404, str(exc))
                elif self.path.startswith("/api/benchmarks"):
                    try:
                        if os.path.isfile(EVAL_JSON_PATH):
                            with open(EVAL_JSON_PATH, "rb") as f:
                                content = f.read()
                        else:
                            content = b"{}"
                        self.send_response(200)
                        self.send_header("Content-Type", "application/json")
                        self.send_header("Content-Length", str(len(content)))
                        self.end_headers()
                        self.wfile.write(content)
                    except Exception as exc:
                        self.send_error(500, str(exc))
                elif self.path.startswith("/api/state"):
                    with node_ref.state_lock:
                        raw_state = node_ref.latest_state_json
                        ppo_data = node_ref.latest_ppo_data
                    if ppo_data is not None and raw_state and raw_state != "{}":
                        try:
                            merged = json.loads(raw_state)
                            merged["ppo"] = ppo_data
                            payload = json.dumps(merged).encode("utf-8")
                        except Exception:
                            payload = raw_state.encode("utf-8")
                    else:
                        payload = raw_state.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Content-Length", str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload)
                else:
                    self.send_error(404, "Not Found")

            def do_POST(self):
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length)
                try:
                    body = json.loads(raw.decode("utf-8"))
                    if self.path == "/api/command":
                        node_ref.publish_command(body)
                    elif self.path == "/api/config":
                        node_ref.publish_config(body)
                    else:
                        self.send_error(404, "Not Found")
                        return
                    resp = b'{"ok":true}'
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(resp)))
                    self.end_headers()
                    self.wfile.write(resp)
                except Exception as exc:
                    self.send_error(400, str(exc))

        server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        server.serve_forever()


def main(args=None):
    rclpy.init(args=args)
    node = LiveDashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
