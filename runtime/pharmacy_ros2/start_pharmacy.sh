#!/usr/bin/env bash
set -Eeuo pipefail

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="$PROJECT_DIR/logs"
PID_FILE="$LOG_DIR/pharmacy_ros2.pid"
MODE="preview"
LAPS=""
COMPETITION=0
ROUTE_FILE="$PROJECT_DIR/config/route.yaml"
VEHICLE_FILE="$PROJECT_DIR/config/vehicle.yaml"
MAP_FILE="$PROJECT_DIR/maps/competition.yaml"

usage() {
    cat <<'EOF'
用法:
  bash ~/pharmacy_ros2/start_pharmacy.sh              # 预览启动，不接底盘
  bash ~/pharmacy_ros2/start_pharmacy.sh --live      # 正式输出到 /cmd_vel
  bash ~/pharmacy_ros2/start_pharmacy.sh --competition --laps 3
  bash ~/pharmacy_ros2/start_pharmacy.sh --status    # 查看状态和最近日志
  bash ~/pharmacy_ros2/start_pharmacy.sh --stop      # 停止本脚本启动的节点

可选:
  --laps N       任务圈数，默认使用节点默认值
  --preview      明确使用预览模式
  --live         正式模式，使用当前底盘参数和点位，不检查校准标志
  --competition  正式模式并在导航就绪后自动开始任务
EOF
}

while [[ "$#" -gt 0 ]]; do
    case "$1" in
        --preview) MODE="preview" ;;
        --live) MODE="live" ;;
        --competition) MODE="live"; COMPETITION=1 ;;
        --status) MODE="status" ;;
        --stop) MODE="stop" ;;
        --laps)
            [[ "$#" -ge 2 ]] || { echo "--laps 需要一个数字"; exit 2; }
            LAPS="$2"
            shift
            ;;
        --help|-h) usage; exit 0 ;;
        *) echo "未知参数: $1"; usage; exit 2 ;;
    esac
    shift
done
if [[ -n "$LAPS" && ! "$LAPS" =~ ^[1-9][0-9]*$ ]]; then
    echo "--laps 必须是正整数"
    exit 2
fi
if [[ "$MODE" == "status" ]]; then
    if [[ -s "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
        echo "运行中，PID: $(cat "$PID_FILE")"
    else
        echo "未发现运行中的启动进程"
    fi
    latest="$(find "$LOG_DIR" -maxdepth 1 -type f -name '*.log' -printf '%T@ %p\n' 2>/dev/null | sort -nr | head -n1 | cut -d' ' -f2- || true)"
    if [[ -n "$latest" ]]; then
        echo "最近日志: $latest"
        tail -n 30 "$latest"
    fi
    exit 0
fi

if [[ "$MODE" == "stop" ]]; then
    if [[ -s "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
        pid="$(cat "$PID_FILE")"
        kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
        rm -f "$PID_FILE"
        echo "已停止启动进程组: $pid"
    else
        echo "没有需要停止的启动会话"
    fi
    exit 0
fi

if [[ ! -f "$PROJECT_DIR/install/setup.bash" ]]; then
    echo "工程尚未编译，当前部署不完整。请由维护者先执行一次:"
    echo "  cd $PROJECT_DIR && colcon build --symlink-install --packages-select pharmacy_ros2"
    exit 1
fi

mkdir -p "$LOG_DIR"
if [[ -s "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    echo "已经有启动进程: $(cat "$PID_FILE")"
    echo "先查看: bash ~/pharmacy_ros2/start_pharmacy.sh --status"
    exit 1
fi

stamp="$(date +%Y%m%d_%H%M%S)"
log="$LOG_DIR/${stamp}_${MODE}.log"
launch_args=(
    "autonomous.launch.py"
    "preview:=$([[ "$MODE" == "preview" ]] && echo true || echo false)"
    "vehicle_file:=$VEHICLE_FILE"
    "map:=$MAP_FILE"
    "route_file:=$ROUTE_FILE"
    "chassis_enabled:=$([[ "$MODE" == "live" ]] && echo true || echo false)"
)
if [[ -n "$LAPS" ]]; then
    launch_args+=("laps:=$LAPS")
fi

set +u
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
    source "$HOME/pharmacy_ws/install/setup.bash"
fi
source "$PROJECT_DIR/install/setup.bash"
export PHARMACY_LOG_DIR="$PROJECT_DIR/log"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PHARMACY_LOG_DIR/ros}"
set -u

command="cd $(printf '%q' "$PROJECT_DIR"); source /opt/ros/humble/setup.bash; "
if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
    command+="source $(printf '%q' "$HOME/pharmacy_ws/install/setup.bash"); "
fi
command+="source $(printf '%q' "$PROJECT_DIR/install/setup.bash"); "
printf -v launch_command '%q ' ros2 launch pharmacy_ros2 "${launch_args[@]}"
command+="exec $launch_command"

setsid bash -lc "$command" >>"$log" 2>&1 < /dev/null &
pid="$!"
echo "$pid" > "$PID_FILE"
sleep 1
if ! kill -0 "$pid" 2>/dev/null; then
    echo "启动失败，日志: $log"
    rm -f "$PID_FILE"
    tail -n 40 "$log"
    exit 1
fi
printf '已启动，PID: %s\n模式: %s\n日志: %s\n' "$pid" "$MODE" "$log"
if [[ "$MODE" == "preview" ]]; then
  # 预览模式在发起比赛任务前返回，便于先检查节点或地图。
    echo "预览速度话题: /pharmacy/preview/cmd_vel"
else
    echo "正式速度话题: /cmd_vel"
fi
if [[ "$COMPETITION" == "1" ]]; then
    setsid bash -lc '
        set -Eeo pipefail
        source /opt/ros/humble/setup.bash
        if [[ -f "$HOME/pharmacy_ws/install/setup.bash" ]]; then
            source "$HOME/pharmacy_ws/install/setup.bash"
        fi
        source "'"$PROJECT_DIR"'/install/setup.bash"
        set -u
        for _ in $(seq 1 60); do
            if ros2 service list 2>/dev/null | grep -qx "/pharmacy/start"; then
                ros2 service call /pharmacy/start std_srvs/srv/Trigger "{}" >>"'"$log"'" 2>&1
                exit $?
            fi
            sleep 1
        done
        echo "任务启动超时：/pharmacy/start 未就绪" >>"'"$log"'"
        exit 1
    ' </dev/null >/dev/null 2>&1 &
    echo "比赛任务: 等待导航和任务节点就绪后自动开始"
fi
echo "查看状态: bash ~/pharmacy_ros2/start_pharmacy.sh --status"
echo "停止:     bash ~/pharmacy_ros2/start_pharmacy.sh --stop"
