#!/usr/bin/env bash
# 驾驶由另一个终端负责，标点终端在操作者确认时读取定位。
set -euo pipefail

# Interactive waypoint recorder for the new ROS 2 route.
# This script only reads map->base_link and never publishes motion commands.

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROUTE_FILE="${ROUTE_FILE:-$PROJECT_DIR/config/route.yaml}"
exec 9>"$PROJECT_DIR/.waypoint_recorder.lock"
flock -n 9 || { echo "已有标点程序运行，请回到原窗口操作。"; exit 1; }

set +u
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ws/install/setup.bash"
fi
if [[ ! -f "$PROJECT_DIR/install/setup.bash" ]]; then
    echo "错误：ROS2 工程尚未编译：$PROJECT_DIR/install/setup.bash"
    echo "先执行：cd $PROJECT_DIR && colcon build --symlink-install --packages-select pharmacy_ros2"
    exit 1
fi
source "$PROJECT_DIR/install/setup.bash"
set -u

python3 - "$PROJECT_DIR" <<'PY'
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped

rclpy.init()
node = rclpy.create_node("waypoint_localization_setup")
seen = {}
subscriptions = [
    node.create_subscription(LaserScan, "/scan", lambda m: seen.update(scan=time.monotonic()), qos_profile_sensor_data),
    node.create_subscription(Odometry, "/odom", lambda m: seen.update(odom=time.monotonic()), qos_profile_sensor_data),
]
initial = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)

def running(executables):
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            args = (entry / "cmdline").read_bytes().split(b"\0")
        except OSError:
            continue
        if any(Path(arg.decode(errors="replace")).name in executables
               for arg in args if arg):
            return True
    return False

def start_launch(arguments, filename):
    log_path = Path(sys.argv[1]) / "logs" / filename
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("a") as log:
        subprocess.Popen(
            ["ros2", "launch", "pharmacy_ros2"] + arguments,
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True, close_fds=True,
        )
    return log_path

try:
    end = time.monotonic() + 5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    names = set(node.get_node_names())
    required = {"amcl", "map_server"}
    if (node.count_publishers("/scan") == 0
            and not running({"lslidar_driver_node"})):
        log_path = start_launch(["lidar.launch.py"], "waypoint_lidar.log")
        print("已启动雷达。日志：" + str(log_path), flush=True)
    if not names.intersection(required) and not running(required):
        log_path = start_launch(
            ["navigation.launch.py", "preview:=true", "localization_only:=true"],
            "waypoint_localization.log",
        )
        print("已启动地图和 AMCL 定位，不启动任务或运动控制。日志：" + str(log_path), flush=True)
    else:
        print("等待现有地图和 AMCL 节点就绪，不重复启动。", flush=True)
    end = time.monotonic() + 25
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        if (all(now - seen.get(key, -float("inf")) < 2 for key in ("scan", "odom"))
                and initial.get_subscription_count() > 0
                and required.issubset(set(node.get_node_names()))):
            print("雷达、里程计和 AMCL 已就绪。请在 START 按回车初始化定位。", flush=True)
            break
    else:
        missing = [key for key in ("scan", "odom")
                   if time.monotonic() - seen.get(key, -float("inf")) >= 2]
        if not initial.get_subscription_count():
            missing.append("AMCL /initialpose")
        missing.extend(sorted(required - set(node.get_node_names())))
        raise SystemExit("标点前置未就绪：" + ", ".join(missing)
                         + "；请检查 logs/waypoint_localization.log，尚未修改点位。")
finally:
    node.destroy_node()
    rclpy.shutdown()
PY

mkdir -p "$(dirname "$ROUTE_FILE")"
if [[ -f "$ROUTE_FILE" ]]; then
    backup="${ROUTE_FILE}.bak_before_rerecord_$(date +%Y%m%d_%H%M%S)"
    cp -a "$ROUTE_FILE" "$backup"
    echo "已备份旧点位：$backup"
fi

python3 - "$ROUTE_FILE" <<'PY'
from pathlib import Path
import sys
import yaml

path = Path(sys.argv[1])
data = yaml.safe_load(path.read_text(encoding="utf-8")) if path.exists() else {}
data = data or {}
data["calibrated"] = False
data.setdefault("coordinates", {})
path.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
PY

declare -a NAMES=(START QR1 C A B QR2 LAB1 LAB2 LAB3 LAB4)
declare -a LABELS=("起点 START" "二维码1 QR1" "取样区 C" "取样区 A" "取样区 B" "二维码2 QR2" "化验区 1" "化验区 2" "化验区 3" "化验区 4")

echo
echo "批量重新标点开始。顺序：起点 -> QR1 -> C -> A -> B -> QR2 -> 1 -> 2 -> 3 -> 4"
echo "请另开一个 SSH 窗口启动手柄并驾驶；本窗口只在你按回车后读取当前位置。"
echo "本脚本不会自动让车移动。每个点停稳、摆正后按回车。"
echo "START 必须放在原地图起点、车头沿原方向；若尚未定位，将用原 START 初始化 AMCL。"
echo "不要把任意新位置作为地图原点；如原起点已改变，请先在 RViz 用 2D Pose Estimate 定位。"
echo

for i in "${!NAMES[@]}"; do
    echo "[$((i + 1))/10] 请把车放到：${LABELS[$i]}"
    read -r -p "确认停稳并摆正后按 Enter 保存，输入 q 退出：" answer
    [[ "$answer" == "q" || "$answer" == "Q" ]] && { echo "已退出，route.yaml 保持未校准。"; exit 2; }
    init_args=()
    [[ "$i" == "0" ]] && init_args+=(--initialize-from-start)
    until ros2 run pharmacy_ros2 record_waypoint "${NAMES[$i]}" --file "$ROUTE_FILE" "${init_args[@]}"; do
        read -r -p "本点未保存。修复定位后按 Enter 重试本点，输入 q 退出：" answer
        [[ "$answer" == "q" || "$answer" == "Q" ]] && exit 2
    done
done

echo
echo "10 个点已记录：$ROUTE_FILE"
echo "请检查坐标后再把 calibrated 改为 true；本脚本不会自动解锁正式运动。"
