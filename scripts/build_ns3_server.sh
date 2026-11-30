#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -n "${NS3_DIR:-}" ] && [ -d "$NS3_DIR/build/lib" ]; then
  :
elif [ -d "$HOME/ns-allinone-3.42/ns-3.42/build/lib" ]; then
  NS3_DIR="$HOME/ns-allinone-3.42/ns-3.42"
elif [ -d "$HOME/ns-3-dev/build/lib" ]; then
  NS3_DIR="$HOME/ns-3-dev"
else
  echo "[ERROR] Cannot locate built NS-3 directory. Set NS3_DIR=/path/to/ns-3.x" >&2
  exit 1
fi

CORE_LIB="$(ls "$NS3_DIR/build/lib"/libns3*-core-default.so 2>/dev/null | head -n 1 || true)"
if [ -z "$CORE_LIB" ]; then
  echo "[ERROR] Cannot find libns3*-core-default.so in $NS3_DIR/build/lib" >&2
  exit 1
fi
NS3_LIB_PREFIX="$(basename "$CORE_LIB" | sed -E 's/^lib(ns3[^-]*|ns3-dev)-core-default\.so$/\1/')"

SRC="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server.cc"
OUT_BIN="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server"

echo "[Build] Compiling NS-3 Dual-Tier UAV-IoT Relay Server against $NS3_DIR ($NS3_LIB_PREFIX)..."

g++ -std=c++20 -O2 -Wall -Wextra \
  -DPBL3_PROJECT_DIR="\"$PROJECT_DIR\"" \
  -I"$NS3_DIR/build/include" \
  "$SRC" \
  -L"$NS3_DIR/build/lib" \
  -Wl,-rpath,"$NS3_DIR/build/lib" \
  -l"${NS3_LIB_PREFIX}-core-default" \
  -l"${NS3_LIB_PREFIX}-network-default" \
  -l"${NS3_LIB_PREFIX}-mobility-default" \
  -l"${NS3_LIB_PREFIX}-propagation-default" \
  -l"${NS3_LIB_PREFIX}-wifi-default" \
  -l"${NS3_LIB_PREFIX}-internet-default" \
  -l"${NS3_LIB_PREFIX}-applications-default" \
  -o "$OUT_BIN"

echo "[OK] Built NS-3 binary: $OUT_BIN"
