#!/usr/bin/env bash
set -euo pipefail

if [[ "${1:-}" != "--key-state-stdin" ]]; then
    echo "SSH 终端不支持可靠的组合键控制。请在电脑 PowerShell 运行："
    echo 'python H:\linghangbei\rdk\keyboard_control.py'
    exit 2
fi

set +u
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ws/install/setup.bash"
fi
if [[ -f "$HOME/pharmacy_ros2/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ros2/install/setup.bash"
fi
set -u

script="$HOME/pharmacy_ros2/pharmacy_ros2/keyboard_teleop.py"
if [[ ! -f "$script" ]]; then
    echo "错误：找不到 $script" >&2
    exit 1
fi
exec 9>/tmp/pharmacy_ros2_keyboard.lock
if ! flock -n 9; then
    echo "错误：已有键盘控制窗口，请先按 Q 退出旧窗口。" >&2
    exit 1
fi
echo "正在启动键盘节点：pharmacy_keyboard_teleop"
driver_pid=""
driver_log="$HOME/pharmacy_ros2/keyboard_c30d.log"

cleanup() {
    # Only stop the driver owned by this keyboard session.
    if [[ -n "$driver_pid" ]]; then
        kill -TERM "$driver_pid" 2>/dev/null || true
        wait "$driver_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT

# DDS 发现节点可能延迟，底盘串口是否已被占用以驱动持有的文件锁为准。
if flock -n /tmp/pharmacy_ros2_c30d.lock true; then
    echo "正在启动底盘驱动..."
    python3 -u "$HOME/pharmacy_ros2/pharmacy_ros2/c30d_driver_node.py" \
        --ros-args \
        -p port:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C2C058772-if00 \
        -p feedback_required:=true \
        -p max_linear_speed:=0.25 \
        -p max_angular_speed:=0.8 \
        >"$driver_log" 2>&1 9>&- &
    driver_pid=$!
else
    echo "复用当前底盘驱动，等待通信连接..."
fi

status=0
python3 -u "$script" "$@" 9>&- || status=$?
echo "键盘节点已退出，退出码：$status"
exit "$status"
