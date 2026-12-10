#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
root="$PWD"
mode="${1:-check}"
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/pharmacy_ws/install/local_setup.bash" ]]; then
    source "$HOME/pharmacy_ws/install/local_setup.bash"
fi
sha256sum --check --quiet SHA256SUMS
if [[ "$mode" == build ]]; then
    colcon build --packages-select pharmacy_ros2 pharmacy_pace_controller \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
fi
source "$root/install/local_setup.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PHARMACY_TEST_RAW_MAP=1 PHARMACY_VISION=false
export PYTHONNOUSERSITE=1
python3 - "$root" <<'PY'
from pathlib import Path
import sys
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from pharmacy_ros2 import task_state_node, c30d_driver_node, c30d_protocol, qr2_approach, keepout, station_plan
from pharmacy_ros2.navigation_config import build_parameters

root = Path(sys.argv[1])
pkg = root / "src/pharmacy_ros2"
def require(condition, message):
    if not condition:
        raise SystemExit(message)
for name in ("pharmacy_ros2", "pharmacy_pace_controller"):
    require(Path(get_package_prefix(name)).resolve() == root / "install" / name,
            "Incorrect ROS overlay: " + name)
for module in (task_state_node, c30d_driver_node, c30d_protocol, qr2_approach, keepout, station_plan):
    path = Path(module.__file__).resolve()
    require(path.is_relative_to(root / "install") and
            path.read_bytes() == (pkg / "pharmacy_ros2" / path.name).read_bytes(),
            "Incorrect installed module: " + str(path))
share = Path(get_package_share_directory("pharmacy_ros2"))
for directory in ("config", "maps", "launch"):
    for path in (pkg / directory).iterdir():
        if path.is_file():
            require((share / directory / path.name).read_bytes() == path.read_bytes(),
                    "Installed file differs: " + str(path))
vehicle = yaml.safe_load((share / "config/vehicle.yaml").read_text())
defaults = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
nav = build_parameters(defaults, vehicle, share, False)["controller_server"]["ros__parameters"]
require(Path(nav["Pace"]["reference"]) == share / "config" / vehicle["trajectory_reference"],
        "Pace reference mismatch")
require("PickupBend" in nav["controller_plugins"], "Missing station controller")
require(abs(c30d_protocol.limited_wire_yaw(.45, 1.009, vehicle["wheelbase"],
        vehicle["max_steering_angle"], vehicle["max_angular_speed"], False, -1.) - 1.009) < 1e-6,
        "C30D wire yaw unit mismatch")
print("Installed task, controller configuration, trajectory, map and wire yaw verified.")
PY
case "$mode" in
    build|check) ;;
    prepare|lap)
        ros2 pkg prefix lslidar_driver >/dev/null
        for device in /dev/ttyACM0 /dev/serial/by-id/usb-1a86_USB_Single_Serial_5C98184682-if00; do
            [[ -c "$device" && -r "$device" && -w "$device" ]] || { echo "Serial port unavailable: $device"; exit 1; }
        done
        args=(--timeout 180)
        [[ "$mode" != prepare ]] || args+=(--prepare-only)
        exec python3 "$root/src/pharmacy_ros2/tools/video_test.py" "${args[@]}"
        ;;
    *) echo "Usage: bash physical.sh {build|check|prepare|lap}" >&2; exit 2 ;;
esac
