#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STEPS="${1:-300000}"

echo "================================================================"
echo " Training SB3 Wireless Optimization Suite: ASPOR, SPOR, PPO, DDPG ($STEPS steps)"
echo "================================================================"
python3 "$PROJECT_DIR/ppo/train_ppo.py" --steps "$STEPS" --n-envs 8 --seed 42 --eval-freq 15000
echo "================================================================"
echo " Running Comprehensive Multi-Scenario Evaluation & Plots..."
echo "================================================================"
python3 "$PROJECT_DIR/ppo/evaluate_ppo.py"
