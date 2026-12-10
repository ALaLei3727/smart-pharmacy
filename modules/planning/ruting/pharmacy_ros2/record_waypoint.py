import argparse
import math
import os
from pathlib import Path
import shutil
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
import yaml


def main():
    # 标点保存地图坐标和车头朝向，采集时使用 map 到 base_link 的定位变换。
    parser = argparse.ArgumentParser()
    parser.add_argument("name", choices=["START", "QR1", "QR2", "A", "B", "C", "LAB1", "LAB2", "LAB3", "LAB4"])
    parser.add_argument("--file", required=True)
    parser.add_argument("--initialize-from-start", action="store_true",
                        help="Only at START: seed missing AMCL localization from the existing map start")
    args = parser.parse_args()
    if args.initialize_from_start and args.name != "START":
        parser.error("--initialize-from-start is only valid for START")
    rclpy.init()
    node = Node("pharmacy_waypoint_recorder")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    started = time.monotonic()
    deadline = started + 25
    initial_pose = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    initialized = False
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                transform = buffer.lookup_transform("map", "base_link", Time())
            except TransformException:
                if (args.initialize_from_start and not initialized
                        and time.monotonic() - started > 3
                        and initial_pose.get_subscription_count() > 0
                        and buffer.can_transform("odom", "base_link", Time())
                        and not buffer.can_transform("map", "odom", Time())):
                    path = Path(args.file).expanduser().resolve()
                    data = yaml.safe_load(path.read_text(encoding="utf-8"))
                    pose = data.get("coordinates", {}).get("START")
                    if (not isinstance(pose, list) or len(pose) != 3
                            or any(type(v) not in (int, float) or not math.isfinite(v)
                                   for v in pose)):
                        raise SystemExit("No valid original START pose; initialize with RViz 2D Pose Estimate")
                    message = PoseWithCovarianceStamped()
                    message.header.frame_id = "map"
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.pose.pose.position.x, message.pose.pose.position.y = map(float, pose[:2])
                    message.pose.pose.orientation.z = math.sin(pose[2]/2)
                    message.pose.pose.orientation.w = math.cos(pose[2]/2)
                    message.pose.covariance[0] = message.pose.covariance[7] = .04
                    message.pose.covariance[35] = .0685
                    initial_pose.publish(message)
                    initialized = True
                    print("Initial pose sent from original map START; waiting for live localization",
                          flush=True)
                continue
            stamp = transform.header.stamp
            age = (node.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec)/1e9
            if not 0 <= age < 1:
                continue
            q, p = transform.transform.rotation, transform.transform.translation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            path = Path(args.file).expanduser().resolve()
            data = yaml.safe_load(path.read_text(encoding="utf-8")) if path.exists() else {}
            data = data or {}
            data.setdefault("coordinates", {})[args.name] = [p.x, p.y, yaw]
            data["calibrated"] = {"START", "QR1", "QR2", "A", "B", "C", "LAB1", "LAB2", "LAB3", "LAB4"}.issubset(data["coordinates"])
            if path.exists():
                shutil.copy2(path, str(path) + ".bak." + str(time.time_ns()))
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(path.suffix + ".tmp")
            temporary.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
            os.replace(temporary, path)
            print(args.name, data["coordinates"][args.name], "saved:", path)
            return
        raise SystemExit("No fresh map -> base_link transform; check AMCL initial pose, /scan and /odom. No waypoint saved.")
    finally:
        del listener
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
