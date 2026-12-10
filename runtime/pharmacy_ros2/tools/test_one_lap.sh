#!/usr/bin/env bash
# 单圈实测入口，准备运行环境后将测试选项交给记录程序。
set -eo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ws/install/setup.bash"
fi
source "$PROJECT_DIR/install/setup.bash"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export PYTHONUNBUFFERED=1
exec python3 "$PROJECT_DIR/tools/video_test.py" "$@"
