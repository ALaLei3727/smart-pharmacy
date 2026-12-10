#!/usr/bin/env bash
# 单独检查定位链路，便于在派发任务前排查雷达和地图。
set -e
source /opt/ros/humble/setup.bash
source "$HOME/pharmacy_ws/install/setup.bash"
source "$HOME/pharmacy_ros2/install/setup.bash"
python3 - <<'PY'
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from pharmacy_ros2.navigation_config import build_parameters

root = Path.home() / "pharmacy_ros2"
out = root / "logs" / ("localization_" + time.strftime("%Y%m%d_%H%M%S"))
out.mkdir(parents=True)
vehicle = yaml.safe_load((root / "config/vehicle.yaml").read_text())
route = yaml.safe_load((root / "config/route.yaml").read_text())
defaults = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
params = build_parameters(defaults, vehicle, root, True)
params["map_server"]["ros__parameters"]["yaml_filename"] = str(root / "maps/competition.yaml")
param_file = out / "parameters.yaml"
param_file.write_text(yaml.safe_dump(params))
processes, logs = [], []
rclpy.init()
node = rclpy.create_node("pharmacy_localization_check")
buffer = Buffer()
listener = TransformListener(buffer, node)
data = {}
for topic, kind, qos in (
    ("/scan", LaserScan, qos_profile_sensor_data),
    ("/odom", Odometry, qos_profile_sensor_data),
    ("/amcl_pose", PoseWithCovarianceStamped, 10),
    ("/map", OccupancyGrid, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
):
    node.create_subscription(kind, topic, lambda msg, key=topic: data.__setitem__(key, msg), qos)
initial = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
refresh = node.create_client(Empty, "/request_nomotion_update")

def start(args, name):
    log = (out / (name + ".log")).open("w")
    logs.append(log)
    processes.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))

try:
    names = subprocess.check_output(["ps", "-eo", "args"], text=True)
    if any(x in names for x in ("/lib/pharmacy_ros2/c30d_driver_node", "/lib/lslidar_driver/lslidar_driver_node", "/lib/nav2_amcl/amcl")):
        raise RuntimeError("Existing hardware/localization nodes found; refusing duplicate drivers")
    start(["ros2", "launch", "pharmacy_ros2", "c30d.launch.py", "chassis_enabled:=true", "chassis_max_speed:=0.0", "chassis_max_angular_speed:=0.0"], "chassis")
    start(["ros2", "launch", "pharmacy_ros2", "lidar.launch.py"], "lidar")
    args = ["ros2", "run", "tf2_ros", "static_transform_publisher"]
    for name, value in zip(("x", "y", "z", "roll", "pitch", "yaw"), vehicle["laser_pose"]):
        args += ["--" + name, str(value)]
    start(args + ["--frame-id", vehicle["base_frame"], "--child-frame-id", "laser"], "laser_tf")
    for pkg, executable in (("nav2_map_server", "map_server"), ("nav2_amcl", "amcl")):
        start(["ros2", "run", pkg, executable, "--ros-args", "--params-file", str(param_file)], executable)
    lifecycle = out / "lifecycle.yaml"
    lifecycle.write_text(yaml.safe_dump({"localization_lifecycle": {"ros__parameters": {"autostart": True, "node_names": ["map_server", "amcl"]}}}))
    start(["ros2", "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args", "-r", "__node:=localization_lifecycle", "--params-file", str(lifecycle)], "lifecycle")
    deadline = time.monotonic() + 40
    seeded = False
    last_refresh = 0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not seeded and "/map" in data and "/odom" in data and initial.get_subscription_count():
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = node.get_clock().now().to_msg()
            x, y, yaw = route["coordinates"]["START"]
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.12
            initial.publish(msg)
            seeded = True
            print("Initial pose seeded from REFERENCE START; not a calibrated point", flush=True)
        if seeded and refresh.service_is_ready() and time.monotonic() - last_refresh > 1:
            refresh.call_async(Empty.Request())
            last_refresh = time.monotonic()
    missing = [key for key in ("/map", "/scan", "/odom", "/amcl_pose") if key not in data]
    if missing:
        raise RuntimeError("Missing data: " + str(missing))
    transform = buffer.lookup_transform("map", "laser", Time()).transform
    q = transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    scan, grid = data["/scan"], data["/map"]
    cells = np.array(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
    distances = cv2.distanceTransform((cells < 65).astype(np.uint8), cv2.DIST_L2, 5) * grid.info.resolution
    errors, endpoints = [], []
    origin = grid.info.origin
    oq = origin.orientation
    oyaw = math.atan2(2*(oq.w*oq.z+oq.x*oq.y),1-2*(oq.y*oq.y+oq.z*oq.z))
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min < r < scan.range_max:
            continue
        a = yaw + scan.angle_min + i * scan.angle_increment
        dx = transform.translation.x + r * math.cos(a) - origin.position.x
        dy = transform.translation.y + r * math.sin(a) - origin.position.y
        col = math.floor((math.cos(oyaw)*dx+math.sin(oyaw)*dy)/grid.info.resolution)
        row = math.floor((-math.sin(oyaw)*dx+math.cos(oyaw)*dy)/grid.info.resolution)
        if 0 <= row < grid.info.height and 0 <= col < grid.info.width and cells[row,col] >= 0:
            errors.append(float(distances[row,col]))
            endpoints.append((col,row))
    pose = data["/amcl_pose"].pose
    report = {"reference_seed_only": True, "matched_endpoints": len(errors),
              "median_wall_error_m": float(np.median(errors)) if errors else None,
              "fraction_within_10cm": float(np.mean(np.array(errors) <= .1)) if errors else 0,
              "amcl_xy": [pose.pose.position.x, pose.pose.position.y],
              "amcl_xy_variance": [pose.covariance[0], pose.covariance[7]],
              "odom_speed": data["/odom"].twist.twist.linear.x}
    image = np.full((*cells.shape, 3), 160, dtype=np.uint8)
    image[cells == 0] = 245
    image[cells >= 65] = 25
    for col,row in endpoints:
        cv2.circle(image,(col,row),1,(30,30,230),-1)
    cv2.imwrite(str(out/"scan_map.png"),cv2.resize(np.flipud(image),(grid.info.width*3,grid.info.height*3),interpolation=cv2.INTER_NEAREST))
    (out/"report.json").write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2),flush=True)
    print("REPORT_DIR="+str(out),flush=True)
finally:
    for p in processes:
        try:
            os.killpg(p.pid,signal.SIGINT)
        except ProcessLookupError:
            pass
    time.sleep(2)
    for p in processes:
        try:
            os.killpg(p.pid,signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid,signal.SIGKILL)
            p.wait()
    for log in logs:
        log.close()
    node.destroy_node()
    rclpy.shutdown()
    print("LOCALIZATION_CHECK_STOPPED; no navigation goals sent",flush=True)
PY
