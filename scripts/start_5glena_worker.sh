#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="${WIC_PROJECT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
LENA_BIN="$PROJECT_DIR/ns3_sim/uav_iot_5glena_server"

if [ ! -x "$LENA_BIN" ]; then
  echo "[Build] 5G-LENA server binary not found, building..."
  bash "$PROJECT_DIR/scripts/build_5glena_server.sh"
fi

PORT="${LENA_PORT:-9998}"
WINDOW_MS="${LENA_WINDOW_MS:-20}"
NUMEROLOGY="${LENA_NUMEROLOGY:-0}"
FG_USERS="${LENA_FG_USERS:-8}"
MAX_USERS="${LENA_MAX_USERS:-80}"
MIMO="${LENA_MIMO:-1}"
BEAMFORMING="${LENA_BEAMFORMING:-DirectPathBeamforming}"
GNB_ROWS="${LENA_GNB_ROWS:-2}"
GNB_COLS="${LENA_GNB_COLS:-4}"

LAN_IPS=$(hostname -I 2>/dev/null || echo "127.0.0.1")
echo "================================================================"
echo " 5G-LENA Full-Stack NR Worker Server (Standalone / Remote LAN)"
echo "  * Listening UDP Port : $PORT"
echo "  * Window / Numerology: ${WINDOW_MS} ms | mu=${NUMEROLOGY} | Split-UE FG=${FG_USERS}/${MAX_USERS}"
echo "  * Massive MIMO / BF  : mimo=${MIMO} | gNB=${GNB_ROWS}x${GNB_COLS}x2 | BF=${BEAMFORMING}"
echo "  * LAN IP(s)          : $LAN_IPS"
echo "  -> On Main Machine Web UI, set Host IP to one of the IPs above"
echo "     or start main machine with: LENA_HOST=<THIS_IP> bash scripts/start_live.sh"
echo "================================================================"

exec "$LENA_BIN" \
  --port="$PORT" \
  --window-ms="$WINDOW_MS" \
  --numerology="$NUMEROLOGY" \
  --fg-users="$FG_USERS" \
  --max-users="$MAX_USERS" \
  --mimo="$MIMO" \
  --beamforming="$BEAMFORMING" \
  --gnb-rows="$GNB_ROWS" \
  --gnb-cols="$GNB_COLS" \
  "$@"
