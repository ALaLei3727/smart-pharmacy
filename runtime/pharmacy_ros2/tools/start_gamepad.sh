#!/usr/bin/env bash
set -euo pipefail

# ROS 2 Xbox-style gamepad teleoperation for the C30D driver.
# 轴 1 控制前后速度，轴 3 控制转向，按住 LB（按钮 4）使能手柄。

# ROS 2 setup uses optional variables that are not compatible with nounset.
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ws/install/setup.bash"
fi
if [[ -f "$HOME/pharmacy_ros2/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ros2/install/setup.bash"
fi
set -u

if ! ros2 pkg prefix joy >/dev/null 2>&1; then
    echo "错误：未安装 ROS2 joy 包。"
    exit 1
fi
if ! ros2 pkg prefix teleop_twist_joy >/dev/null 2>&1; then
    echo "错误：未安装 ROS2 teleop_twist_joy 包。"
    exit 1
fi

echo "手柄已启动：按住 LB(button 4) 才会输出速度。"
echo "摇杆1=前进/后退，摇杆3=转向；松开 LB 或 Ctrl-C 会停止输出。"

ros2 run joy joy_node &
joy_pid=$!
trap 'kill "$joy_pid" 2>/dev/null || true' EXIT INT TERM

ros2 run teleop_twist_joy teleop_node \
    --ros-args \
    -p require_enable_button:=true \
    -p enable_button:=4 \
    -p axis_linear.x:=1 \
    -p scale_linear.x:=0.25 \
    -p scale_linear_turbo.x:=0.35 \
    -p axis_angular.yaw:=3 \
    -p scale_angular.yaw:=0.80 \
    -p scale_angular_turbo.yaw:=1.00 \
    -r cmd_vel:=/cmd_vel
