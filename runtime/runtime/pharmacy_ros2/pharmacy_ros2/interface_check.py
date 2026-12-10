"""Check whether an external hardware integration satisfies the software contract."""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class InterfaceCheck(Node):
    def __init__(self):
        super().__init__("pharmacy_interface_check")
        self.last = {}
        self.odom_frame = ""
        self.base_frame = ""

        self.create_subscription(
            LaserScan,
            "/scan",
            lambda msg: self._mark("scan", msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            "/odom",
            self._odom,
            qos_profile_sensor_data,
        )
        self.command = self.create_publisher(Twist, "/pharmacy/interface_check/cmd_vel", 1)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _mark(self, key, _msg):
        self.last[key] = time.monotonic()

    def _odom(self, msg):
        self.last["odom"] = time.monotonic()
        self.odom_frame = msg.header.frame_id
        self.base_frame = msg.child_frame_id


def fresh(last, key, maximum_age=1.0):
    stamp = last.get(key)
    return stamp is not None and time.monotonic() - stamp <= maximum_age


def main():
    parser = argparse.ArgumentParser(
        description="Validate the generic smart-pharmacy ROS hardware interface."
    )
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument(
        "--require-localization",
        action="store_true",
        help="Also require a map -> base_link transform.",
    )
    args = parser.parse_args()

    rclpy.init()
    node = InterfaceCheck()
    deadline = time.monotonic() + args.timeout

    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if fresh(node.last, "scan") and fresh(node.last, "odom"):
                break

        results = []
        results.append(("LaserScan /scan", fresh(node.last, "scan")))
        results.append(("Odometry /odom", fresh(node.last, "odom")))
        results.append((
            f"/odom header.frame_id == {args.odom_frame}",
            node.odom_frame == args.odom_frame,
        ))
        results.append((
            f"/odom child_frame_id == {args.base_frame}",
            node.base_frame == args.base_frame,
        ))

        odom_tf = node.tf_buffer.can_transform(
            args.odom_frame,
            args.base_frame,
            rclpy.time.Time(),
        )
        results.append((
            f"TF {args.odom_frame} -> {args.base_frame}",
            bool(odom_tf),
        ))

        if args.require_localization:
            map_tf = node.tf_buffer.can_transform(
                args.map_frame,
                args.base_frame,
                rclpy.time.Time(),
            )
            results.append((
                f"TF {args.map_frame} -> {args.base_frame}",
                bool(map_tf),
            ))

        publishers = node.get_publishers_info_by_topic("/cmd_vel")
        subscribers = node.get_subscriptions_info_by_topic("/cmd_vel")
        results.append((
            "/cmd_vel has a hardware-side subscriber",
            len(subscribers) > 0,
        ))

        print("")
        print("Smart Pharmacy hardware interface check")
        print("=" * 48)
        for label, ok in results:
            print(f"[{'PASS' if ok else 'FAIL'}] {label}")
        print("=" * 48)
        print(f"/cmd_vel publishers currently visible: {len(publishers)}")
        print(f"/cmd_vel subscribers currently visible: {len(subscribers)}")

        failed = [label for label, ok in results if not ok]
        if failed:
            print("RESULT: FAIL")
            print("Fix the failed hardware interface items before live navigation.")
            raise SystemExit(1)

        print("RESULT: PASS")
        print("The external hardware layer satisfies the minimum navigation contract.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
