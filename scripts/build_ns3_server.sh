#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="${WIC_PROJECT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
NS3_DIR="${NS3_DIR:-/home/doantuyen/ns-3-dev}"
SRC="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server.cc"
OUT_BIN="$PROJECT_DIR/ns3_sim/uav_iot_ns3_server"

CORE_LIB=$(find "$NS3_DIR/build/lib" -maxdepth 1 -name 'libns3*-core*.so' | head -n 1)
if [ -z "$CORE_LIB" ]; then
  echo "[ERROR] Could not find libns3*-core*.so in $NS3_DIR/build/lib" >&2
  exit 1
fi
CORE_NAME=$(basename "$CORE_LIB")
CORE_STEM="${CORE_NAME#lib}"
CORE_STEM="${CORE_STEM%.so}"
LIB_PREFIX="${CORE_STEM%%-core*}"
LIB_SUFFIX="${CORE_STEM#*-core}"

echo "[Build] Compiling NS-3 5G NR A2G UAV-IoT Server against $NS3_DIR ($LIB_PREFIX / $LIB_SUFFIX)..."

g++ -std=c++20 -O2 -Wall -Wextra \
  -I"$NS3_DIR/build/include" \
  "$SRC" \
  -L"$NS3_DIR/build/lib" \
  -Wl,-rpath,"$NS3_DIR/build/lib" \
  -l"${LIB_PREFIX}-core${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-network${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-mobility${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-propagation${LIB_SUFFIX}" \
  -o "$OUT_BIN"

echo "[OK] Built NS-3 binary: $OUT_BIN"
