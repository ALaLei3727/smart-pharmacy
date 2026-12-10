"""Stationary integration test. Synthetic TF exists ONLY in an isolated domain.

No camera, lidar, chassis driver, mission start or physical cmd_vel publisher.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ["ROS_DOMAIN_ID"] = "83"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose, NavigateThroughPoses
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from tf2_ros import TransformBroadcaster


def main():
    # 对地图上的任务段请求静态规划，检查规划器能否连通各站点。
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", choices=["differential", "ackermann"], default="ackermann")
    parser.add_argument("--controller-smoke", action="store_true",
                        help="Test both BTs using stationary test TF and preview velocity only")
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    route = yaml.safe_load((project / "config/route.yaml").read_text())
    vehicle = yaml.safe_load((project / "config/vehicle.yaml").read_text())
    vehicle["model"] = args.model
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(vehicle, f)
        profile = f.name
    log_path = project / ("static_navigation_%s.log" % args.model)
    output = log_path.open("w")
    process = subprocess.Popen(
        ["ros2", "launch", "pharmacy_ros2", "navigation.launch.py",
         "preview:=true", "vehicle_file:=" + profile],
        stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node("isolated_static_navigation_test")
    tf = TransformBroadcaster(node)
    odom = node.create_publisher(Odometry, "/odom", 10)
    points = route["coordinates"]
    x, y, yaw = points["START"]

    def broadcast():
        stamp = node.get_clock().now().to_msg()
        root, base = TransformStamped(), TransformStamped()
        for msg, parent, child in ((root, "map", "odom"), (base, "odom", "base_link")):
            msg.header.stamp = stamp
            msg.header.frame_id, msg.child_frame_id = parent, child
            msg.transform.rotation.w = 1.0
        base.transform.translation.x, base.transform.translation.y = float(x), float(y)
        base.transform.rotation.z, base.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        tf.sendTransform([root, base])
        msg = Odometry()
        msg.header = base.header
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation = base.transform.rotation
        odom.publish(msg)

    node.create_timer(0.05, broadcast)
    report = {"model": args.model, "physical_test": False, "dimensions_measured": False, "plans": []}
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")

    def await_future(future, seconds=10):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not future.done():
            raise TimeoutError("ROS request timed out")
        return future.result()

    try:
        ready_nodes = ["map_server", "amcl", "planner_server", "controller_server", "bt_navigator"]
        if vehicle["model"] != "ackermann":
            ready_nodes.append("velocity_smoother")
        for name in ready_nodes:
            service = node.create_client(GetState, "/" + name + "/get_state")
            # Hybrid-A* loads a large heuristic table on the ARM board.
            deadline = time.monotonic() + 90
            active = False
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError("Navigation launch exited; inspect " + str(log_path))
                rclpy.spin_once(node, timeout_sec=0.1)
                if service.service_is_ready():
                    result = await_future(service.call_async(GetState.Request()))
                    if result.current_state.id == 3:
                        active = True
                        break
            node.destroy_client(service)
            if not active:
                raise RuntimeError(name + " did not activate")
        report["lifecycle"] = "all_six_active"
        pairs = [("START", "QR1")]
        pairs += [("QR1", n) for n in ("A", "B", "C")]
        pairs += [("C", "A"), ("C", "B"), ("A", "B")]
        pairs += [(n, "QR2") for n in ("A", "B", "C")]
        pairs += [("QR2", "LAB%d" % n) for n in range(1, 5)]
        pairs += [("LAB%d" % n, "QR1") for n in range(1, 5)]

        def pose(name):
            px, py, angle = points[name]
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = float(px), float(py)
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
            return msg

        for start, end in pairs:
            goal = ComputePathToPose.Goal()
            goal.start, goal.goal = pose(start), pose(end)
            goal.use_start, goal.planner_id = True, "GridBased"
            before = time.monotonic()
            handle = await_future(client.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError("Planning goal rejected")
            result = await_future(handle.get_result_async())
            poses = result.result.path.poses
            report["plans"].append({
                "from": start, "to": end, "status": result.status, "poses": len(poses),
                "seconds": round(time.monotonic()-before, 3),
                "endpoint_error_m": (round(math.hypot(
                    poses[-1].pose.position.x-goal.goal.pose.position.x,
                    poses[-1].pose.position.y-goal.goal.pose.position.y), 4) if poses else None),
            })
        report["passed"] = all(p["status"] == 4 and p["poses"] > 1 for p in report["plans"])
        if args.controller_smoke:
            velocities = []
            subscription = node.create_subscription(
                Twist, "/pharmacy/preview/cmd_vel",
                lambda msg: velocities.append((msg.linear.x, msg.angular.z)), 10)
            report["controller_smoke"] = []
            for action_type, topic in ((NavigateToPose, "/navigate_to_pose"),
                                       (NavigateThroughPoses, "/navigate_through_poses")):
                action = ActionClient(node, action_type, topic)
                handle = None
                try:
                    if not action.wait_for_server(timeout_sec=5):
                        raise RuntimeError(topic + " not ready")
                    goal = action_type.Goal()
                    if action_type == NavigateToPose:
                        goal.pose = pose("QR1")
                    else:
                        goal.poses = [pose("QR1")]
                    velocities.clear()
                    handle = await_future(action.send_goal_async(goal))
                    if not handle.accepted:
                        raise RuntimeError(topic + " rejected test goal")
                    outcome = handle.get_result_async()
                    deadline = time.monotonic() + 8
                    while time.monotonic() < deadline and not outcome.done():
                        rclpy.spin_once(node, timeout_sec=0.05)
                        if any(v > 0 for v, _ in velocities):
                            break
                    passed = any(v > 0 for v, _ in velocities) and not outcome.done()
                    report["controller_smoke"].append({
                        "action": topic, "preview_forward_command": passed,
                        "samples": len(velocities)})
                    report["passed"] = report["passed"] and passed
                    await_future(handle.cancel_goal_async())
                    await_future(outcome)
                    handle = None
                finally:
                    if handle is not None:
                        await_future(handle.cancel_goal_async())
                    action.destroy()
            node.destroy_subscription(subscription)
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
        output.close()
        os.unlink(profile)
        target = project / ("static_navigation_%s.json" % args.model)
        target.write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report.get("passed") else 1


if __name__ == "__main__":
    raise SystemExit(main())
