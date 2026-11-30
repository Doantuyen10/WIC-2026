#!/usr/bin/env bash
echo "================================================================"
echo " Đang xem trực tiếp Log NS-3 (Nhấn Ctrl+C để thoát xem log)"
echo "================================================================"
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
tail -f "$PROJECT_DIR/ns3_live.log"
