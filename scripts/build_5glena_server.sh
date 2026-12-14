#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="${WIC_PROJECT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
NS3_DIR="${NS3_DIR:-/home/doantuyen/ns-3-dev}"
SRC="$PROJECT_DIR/ns3_sim/uav_iot_5glena_server.cc"
OUT_BIN="$PROJECT_DIR/ns3_sim/uav_iot_5glena_server"

NR_LIB=$(find "$NS3_DIR/build/lib" -maxdepth 1 -name 'libns3*-nr*-optimized.so' | head -n 1)
if [ -z "$NR_LIB" ]; then
  NR_LIB=$(find "$NS3_DIR/build/lib" -maxdepth 1 -name 'libns3*-nr*.so' | head -n 1)
fi
if [ -z "$NR_LIB" ]; then
  echo "[ERROR] Could not find libns3*-nr*.so in $NS3_DIR/build/lib (build 5G-LENA contrib/nr first)" >&2
  exit 1
fi

NR_NAME=$(basename "$NR_LIB")
NR_STEM="${NR_NAME#lib}"
NR_STEM="${NR_STEM%.so}"
LIB_PREFIX="${NR_STEM%%-nr*}"
LIB_SUFFIX="${NR_STEM#*-nr}"

EXTRA_INC=()
if [ -d "/usr/include/eigen3" ]; then
  EXTRA_INC+=(-I/usr/include/eigen3)
fi

echo "[Build] Compiling 5G-LENA Full-Stack NR Server against $NS3_DIR ($LIB_PREFIX / $LIB_SUFFIX)..."

g++ -std=c++23 -O3 -Wall -Wno-unused-parameter \
  -I"$NS3_DIR/build/include" \
  "${EXTRA_INC[@]}" \
  "$SRC" \
  -L"$NS3_DIR/build/lib" \
  -Wl,-rpath,"$NS3_DIR/build/lib" \
  -l"${LIB_PREFIX}-nr${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-lte${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-buildings${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-spectrum${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-antenna${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-propagation${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-mobility${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-internet${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-applications${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-point-to-point${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-flow-monitor${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-stats${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-config-store${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-network${LIB_SUFFIX}" \
  -l"${LIB_PREFIX}-core${LIB_SUFFIX}" \
  -o "$OUT_BIN"

echo "[OK] Built 5G-LENA binary: $OUT_BIN"
