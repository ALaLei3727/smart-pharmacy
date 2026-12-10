#!/usr/bin/env bash
# 定半径转弯测试入口，传入的方向和半径会交给底盘测试程序。
set -eo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$PROJECT_DIR/install/setup.bash"
export PYTHONUNBUFFERED=1
exec python3 "$PROJECT_DIR/tools/check_fixed_turn.py" "$@"
