#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
work="$(mktemp -d)"
source /opt/ros/humble/setup.bash
source "$HOME/r3_verified/install/setup.bash"
tar -xzf "$here/tested_source.tar.gz" -C "$work"
cp -R "$here/pace_controller/." "$work/pace_controller/"
cp "$here/pharmacy_ros2/pharmacy_ros2/simulation_core.py" "$work/pharmacy_ros2/pharmacy_ros2/"
cp "$here/physical/pharmacy_ros2/pharmacy_ros2/"*.py "$work/pharmacy_ros2/pharmacy_ros2/"
cd "$work"
if ! command -v c++ >/dev/null && command -v g++-11 >/dev/null; then
  export CC=gcc-11 CXX=g++-11
fi
colcon build --base-paths "$work/pace_controller" --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$work/install/local_setup.bash"
cd "$work/pharmacy_ros2"
export PYTHONPATH="$PWD:${PYTHONPATH:-}" PHARMACY_SIM_DOMAIN_ID=101 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OPENBLAS_NUM_THREADS=1
for laps in 1 10; do
  /usr/bin/python3 tools/check_dynamic_navigation.py --mode mission --amcl --samples ABC --lab 3 \
    --stability --lap-limit 47 --laps "$laps" --report-dir "$work/laps_$laps"
done
echo "Reports: $work"
