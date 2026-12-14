#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="${WIC_PROJECT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
export DISPLAY="${DISPLAY:-:0}"
export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/models:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_PARTITION="${GZ_PARTITION:-wic2026_live}"
export PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python

echo "================================================================"
echo " Starting UAV Emergency OFDMA Co-Simulation (Gazebo + ROS 2 + 5G-LENA)"
echo "  * 1 Aerial Base Station UAV | Mobile Users (Maxwell-Boltzmann + Poisson)"
echo "  * 5G Engine: 5G-LENA Full-Stack NR v5.3 Split-UE (${LENA_HOST:-127.0.0.1}:${LENA_PORT:-9998})"
echo "================================================================"

pkill -f "uav_iot_5glena_server" 2>/dev/null || true
pkill -f "uav_iot_relay_world.sdf" 2>/dev/null || true
pkill -f "gz sim" 2>/dev/null || true
pkill -f "uav_fleet_controller" 2>/dev/null || true
pkill -f "iot_network_node" 2>/dev/null || true
pkill -f "ns3_co_sim_bridge" 2>/dev/null || true
pkill -f "ppo_policy_node" 2>/dev/null || true
pkill -f "live_dashboard_node" 2>/dev/null || true
pkill -f "ros_gz_uav_bridge" 2>/dev/null || true
sleep 1

: > "$PROJECT_DIR/ns3_live.log"
GZ_ARGS="-r"
if [ "${HEADLESS:-false}" = "true" ]; then
  GZ_ARGS="-s -r"
fi
echo "[1/3] Launching Gazebo 3D Post-Disaster Urban World ($GZ_ARGS): $PROJECT_DIR/worlds/uav_iot_relay_world.sdf"
gz sim $GZ_ARGS "$PROJECT_DIR/worlds/uav_iot_relay_world.sdf" > "$PROJECT_DIR/gazebo.log" 2>&1 &
GZ_PID=$!

echo "[2/3] Launching ROS 2 + NS-3 Emergency OFDMA Server + SB3 Policy Node + Web Dashboard..."
set +u
for distro in humble jazzy iron rolling; do
  if [ -f "/opt/ros/$distro/setup.bash" ]; then
    source "/opt/ros/$distro/setup.bash"
    break
  fi
done
source "$PROJECT_DIR/ros2_ws/install/setup.bash"
set -u

ros2 launch uav_iot_relay full_simulation.launch.py > "$PROJECT_DIR/ros2_ns3.log" 2>&1 &
ROS_PID=$!

sleep 3
echo "[3/3] System is LIVE!"
echo "  -> Gazebo 3D Window : Running (PID $GZ_PID)"
echo "  -> ROS 2 + NS-3 Stack: Running (PID $ROS_PID)"
echo "  -> Live Web Dashboard: http://localhost:8080"
echo "================================================================"

trap 'kill $GZ_PID $ROS_PID 2>/dev/null || true; exit 0' SIGTERM SIGINT

wait
