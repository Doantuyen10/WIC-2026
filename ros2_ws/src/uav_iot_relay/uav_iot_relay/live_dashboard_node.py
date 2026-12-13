#!/usr/bin/env python3
"""
ROS 2 Node: Live Emergency Communication Web Dashboard Server (`http://localhost:8080`)
Streams real-time Gazebo + ROS 2 + NS-3 + SB3 state,
and forwards interactive flight/algorithm commands (`/uav_fleet/command`) and
scenario parameters (`/emergency/config`: user count J, Poisson P_i, mobility).
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import subprocess
import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


PROJECT_DIR = os.environ.get("WIC_PROJECT_DIR", "/home/doantuyen/WIC-2026")
DASHBOARD_DIR = os.path.join(PROJECT_DIR, "web_dashboard")
DASHBOARD_HTML_PATH = os.path.join(DASHBOARD_DIR, "index.html")
AERIAL_PNG_PATH = os.path.join(DASHBOARD_DIR, "valley_aerial.png")
COMPARE_SCRIPT = os.path.join(PROJECT_DIR, "scripts", "compare_vehicle_vs_uav.py")
COMPARE_DIR = os.path.join(PROJECT_DIR, "comparison_results")
COMPARE_JSON_PATH = os.path.join(COMPARE_DIR, "comparison_summary.json")
COMPARE_CSV_PATH = os.path.join(COMPARE_DIR, "comparison_summary.csv")
COMPARE_PNG_PATH = os.path.join(COMPARE_DIR, "comparison_vehicle_vs_uav.png")


class LiveDashboardNode(Node):
    def __init__(self):
        super().__init__("live_dashboard_node")
        self.declare_parameter("port", 8080)
        self.port = int(self.get_parameter("port").value)

        self.latest_state_json = "{}"
        self.latest_ppo_data = None
        self.state_lock = threading.Lock()
        self.compare_lock = threading.Lock()
        self.compare_state = {"running": False, "error": None}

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

    def start_comparison(self, params: dict) -> dict:
        episodes = max(1, min(30, int(params.get("episodes", 5))))
        demand_prob = max(0.1, min(0.9, float(params.get("demand_prob", 0.5))))
        raw_users = str(params.get("users", "30,60,80"))
        parsed_users = []
        for token in raw_users.split(","):
            token = token.strip()
            if token.isdigit():
                val = max(10, min(80, int(token)))
                if val not in parsed_users:
                    parsed_users.append(val)
        if not parsed_users:
            parsed_users = [30, 60, 80]
        users_csv = ",".join(str(u) for u in parsed_users)

        with self.compare_lock:
            if self.compare_state["running"]:
                return {"ok": True, "running": True, "already_running": True}
            self.compare_state["running"] = True
            self.compare_state["error"] = None

        def _worker():
            err_msg = None
            try:
                cmd = [
                    sys.executable,
                    COMPARE_SCRIPT,
                    "--episodes",
                    str(episodes),
                    "--users",
                    users_csv,
                    "--demand-prob",
                    str(demand_prob),
                    "--port",
                    "19988",
                    "--out-dir",
                    COMPARE_DIR,
                ]
                env = dict(os.environ)
                env["WIC_PROJECT_DIR"] = PROJECT_DIR
                proc = subprocess.run(
                    cmd,
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=180,
                )
                if proc.returncode != 0:
                    err_msg = (proc.stderr or proc.stdout or "Comparison failed")[-400:]
            except Exception as exc:
                err_msg = str(exc)
            finally:
                with self.compare_lock:
                    self.compare_state["running"] = False
                    self.compare_state["error"] = err_msg

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "running": True, "already_running": False}

    def get_comparison_status(self) -> dict:
        with self.compare_lock:
            out = {
                "running": self.compare_state["running"],
                "error": self.compare_state["error"],
                "has_result": False,
                "plot_ts": 0,
                "data": None,
            }
        if os.path.isfile(COMPARE_JSON_PATH):
            try:
                with open(COMPARE_JSON_PATH, "r", encoding="utf-8") as f:
                    out["data"] = json.load(f)
                out["has_result"] = True
            except Exception:
                pass
        if os.path.isfile(COMPARE_PNG_PATH):
            out["plot_ts"] = int(os.path.getmtime(COMPARE_PNG_PATH))
        return out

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
                elif self.path.startswith("/api/compare/status"):
                    payload = json.dumps(node_ref.get_comparison_status()).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Content-Length", str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload)
                elif self.path.startswith("/comparison_vehicle_vs_uav.png"):
                    try:
                        with open(COMPARE_PNG_PATH, "rb") as f:
                            content = f.read()
                        self.send_response(200)
                        self.send_header("Content-Type", "image/png")
                        self.send_header("Cache-Control", "no-cache")
                        self.send_header("Content-Length", str(len(content)))
                        self.end_headers()
                        self.wfile.write(content)
                    except Exception as exc:
                        self.send_error(404, str(exc))
                elif self.path.startswith("/comparison_summary.csv"):
                    try:
                        with open(COMPARE_CSV_PATH, "rb") as f:
                            content = f.read()
                        self.send_response(200)
                        self.send_header("Content-Type", "text/csv; charset=utf-8")
                        self.send_header(
                            "Content-Disposition",
                            'attachment; filename="comparison_vehicle_vs_uav.csv"',
                        )
                        self.send_header("Cache-Control", "no-cache")
                        self.send_header("Content-Length", str(len(content)))
                        self.end_headers()
                        self.wfile.write(content)
                    except Exception as exc:
                        self.send_error(404, str(exc))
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
                        resp = b'{"ok":true}'
                    elif self.path == "/api/config":
                        node_ref.publish_config(body)
                        resp = b'{"ok":true}'
                    elif self.path == "/api/compare/run":
                        resp = json.dumps(node_ref.start_comparison(body)).encode("utf-8")
                    else:
                        self.send_error(404, "Not Found")
                        return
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
