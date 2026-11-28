#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="/home/doantuyen/uav_relay_ros2_ns3"
NS3_DIR="/home/doantuyen/ns-3-dev"
SRC="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server.cc"
OUT_BIN="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server"

echo "[Build] Compiling NS-3 Dual-Tier UAV-IoT Relay Server against $NS3_DIR..."

g++ -std=c++20 -O2 -Wall -Wextra \
  -I"$NS3_DIR/build/include" \
  "$SRC" \
  -L"$NS3_DIR/build/lib" \
  -Wl,-rpath,"$NS3_DIR/build/lib" \
  -lns3-dev-core-default \
  -lns3-dev-network-default \
  -lns3-dev-mobility-default \
  -lns3-dev-propagation-default \
  -lns3-dev-wifi-default \
  -lns3-dev-internet-default \
  -lns3-dev-applications-default \
  -o "$OUT_BIN"

echo "[OK] Built NS-3 binary: $OUT_BIN"
