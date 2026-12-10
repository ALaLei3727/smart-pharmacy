#!/usr/bin/env bash
# 加载 Humble 和项目安装环境，让当前终端能找到已安装的 ROS 包。
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export PHARMACY_LOG_DIR="$project_dir/log"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PHARMACY_LOG_DIR/ros}"
source /opt/ros/humble/setup.bash
if [ -f "$HOME/pharmacy_ws/install/setup.bash" ]; then
    source "$HOME/pharmacy_ws/install/setup.bash"
fi
if [ ! -f "$project_dir/install/setup.bash" ]; then
    echo "Build first: cd $project_dir && colcon build --symlink-install"
    exit 1
fi
source "$project_dir/install/setup.bash"
mode="${1:-prepare}"
if [ "$#" -gt 0 ]; then shift; fi
case "$mode" in
    prepare) exec ros2 launch pharmacy_ros2 pharmacy.launch.py "$@" ;;
    lidar) exec ros2 launch pharmacy_ros2 lidar.launch.py "$@" ;;
    navigation) exec ros2 launch pharmacy_ros2 navigation.launch.py "$@" ;;
    autonomous) exec ros2 launch pharmacy_ros2 autonomous.launch.py "$@" ;;
    generic) exec ros2 launch pharmacy_ros2 generic_autonomous.launch.py "$@" ;;
    check) exec ros2 run pharmacy_ros2 interface_check "$@" ;;
    dreamview) exec ros2 run pharmacy_ros2 dreamview --project "$project_dir" "$@" ;;
    start) exec ros2 service call /pharmacy/start std_srvs/srv/Trigger '{}' ;;
    stop) exec ros2 service call /pharmacy/stop std_srvs/srv/Trigger '{}' ;;
    state) exec ros2 topic echo /pharmacy/state ;;
    *) echo "Usage: bash run.sh {prepare|lidar|navigation|autonomous|generic|check|dreamview|start|stop|state}"; exit 2 ;;
esac
