#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="/home/doantuyen/WIC-2026"
STEPS="${1:-300000}"

echo "================================================================"
echo " Training SB3 5G NR Optimization Suite: SPOR, PPO, DDPG ($STEPS steps)"
echo "================================================================"
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/mpl_cache}"
python3 "$PROJECT_DIR/ppo/train_ppo.py" --steps "$STEPS" --n-envs 8 --seed 42 --eval-freq 10000
echo "================================================================"
echo " Running Comprehensive Multi-Scenario Evaluation & Plots..."
echo "================================================================"
python3 "$PROJECT_DIR/ppo/evaluate_ppo.py"
