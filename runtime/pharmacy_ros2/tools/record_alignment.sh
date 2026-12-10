#!/usr/bin/env bash
# Record a physical run for comparison. Start the mission separately.
set -eo pipefail
source /opt/ros/humble/setup.bash
project=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
mkdir -p "$project/logs"
run=$(mktemp -d "$project/logs/alignment_$(date +%Y%m%d_%H%M%S)_XXXX")
mkdir "$run/config"
cp "$project"/config/{route.yaml,vehicle.yaml,r3plus_simulation.json} "$run/config/"
sha256sum "$project"/maps/competition.* > "$run/map.sha256"
topics=(/pharmacy/state /pharmacy/commanded_path /plan
        /pharmacy/dreamview/nav_cmd_vel /pharmacy/dreamview/chassis_cmd_vel /cmd_vel
        /amcl_pose /odom /tf /tf_static /scan /local_costmap/costmap /rosout)
echo "Recording to $run/bag. Ctrl+C finishes the recording."
exec ros2 bag record -o "$run/bag" "${topics[@]}"
