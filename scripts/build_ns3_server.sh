#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="${WIC_PROJECT_DIR:-/home/doantuyen/WIC-2026}"
NS3_DIR="${NS3_DIR:-/home/doantuyen/ns-3-dev}"
SRC="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server.cc"
OUT_BIN="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server"

echo "[Build] Compiling NS-3 5G NR A2G UAV-IoT Server against $NS3_DIR..."

g++ -std=c++20 -O2 -Wall -Wextra \
  -I"$NS3_DIR/build/include" \
  "$SRC" \
  -L"$NS3_DIR/build/lib" \
  -Wl,-rpath,"$NS3_DIR/build/lib" \
  -lns3-dev-core-default \
  -lns3-dev-network-default \
  -lns3-dev-mobility-default \
  -lns3-dev-propagation-default \
  -lns3-dev-internet-default \
  -lns3-dev-applications-default \
  -o "$OUT_BIN"

echo "[OK] Built NS-3 binary: $OUT_BIN"
