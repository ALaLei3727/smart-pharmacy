#!/usr/bin/env python3
"""Export an isolated, stationary Nav2 global plan for the no-vision route."""
import json
import argparse
import ast
import asyncio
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
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathThroughPoses
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from pharmacy_ros2.keepout import FootprintClearance
from rclpy.action import ActionClient
from tf2_ros import TransformBroadcaster
from pharmacy_ros2.station_plan import pickup_final_reverse, select_station_path, short_pickup_path, path_values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--departure-trial", type=Path,
                        help="Start QR1 -> C from the last stationary sample before motion")
    start = parser.add_mutually_exclusive_group()
    start.add_argument("--after-c-retreat", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                        help="Check C -> A -> B from a measured post-retreat map pose")
    start.add_argument("--a-staging", nargs=6, type=float,
                       metavar=("X", "Y", "YAW", "AX", "AY", "AYAW"),
                       help="Replay measured staging pose and the original A endpoint")
    args = parser.parse_args()
    departure = None
    if args.departure_trial:
        for line in args.departure_trial.read_text(encoding="utf8").splitlines():
            row = json.loads(line)
            task = row.get("task") or {}
            if task.get("position") != "QR1" or task.get("target") != "C":
                if departure is not None:
                    break
                continue
            if abs(row["speed"]) > .01:
                break
            departure = row["pose"]
        if departure is None:
            parser.error("Trial has no stationary QR1 -> C departure")
    # 从规划服务取回各段路径用于预览，实车执行时的选路结果记录在 /pharmacy/commanded_path。
    root = Path(__file__).resolve().parents[1]
    route = yaml.safe_load((root / "config/route.yaml").read_text())
    vehicle = yaml.safe_load((root / "config/vehicle.yaml").read_text())
    vehicle["planner_allow_reversing"] = True
    output = root / "logs" / ("global_plan_" + time.strftime("%Y%m%d_%H%M%S"))
    output.mkdir(parents=True, exist_ok=False)
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump(vehicle, stream)
        profile = stream.name
    nav_log = (output / "navigation_preview.log").open("w")
    process = subprocess.Popen(
        ["ros2", "launch", str(root/"launch/navigation.launch.py"),
         "preview:=true", "localization:=false", "vehicle_file:=" + profile,
         "map:=" + str(root / "maps/competition.yaml")],
        stdout=nav_log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("isolated_mission_global_plan_export")
    def receive_grid(message):
        vehicle["_footprint_clearance"] = FootprintClearance(message, ast.literal_eval(vehicle["footprint"]))
    node.create_subscription(OccupancyGrid, "/pharmacy/planning_map", receive_grid,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    tf = TransformBroadcaster(node)
    odom = node.create_publisher(Odometry, "/odom", 10)
    pose = [0., 0., 0.]

    def broadcast():
        stamp = node.get_clock().now().to_msg()
        root_tf, base_tf = TransformStamped(), TransformStamped()
        for msg, parent, child in ((root_tf, "map", "odom"),
                                   (base_tf, "odom", "base_link")):
            msg.header.stamp = stamp
            msg.header.frame_id, msg.child_frame_id = parent, child
            msg.transform.rotation.w = 1.
        base_tf.transform.translation.x, base_tf.transform.translation.y = pose[:2]
        base_tf.transform.rotation.z = math.sin(pose[2] / 2.)
        base_tf.transform.rotation.w = math.cos(pose[2] / 2.)
        tf.sendTransform([root_tf, base_tf])
        msg = Odometry()
        msg.header = base_tf.header
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[:2]
        msg.pose.pose.orientation = base_tf.transform.rotation
        odom.publish(msg)

    node.create_timer(.05, broadcast)
    client = ActionClient(node, ComputePathThroughPoses, "/compute_path_through_poses")

    def await_future(future, seconds=90.):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Isolated Nav2 preview exited")
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done():
            raise TimeoutError("Nav2 planning request timed out")
        return future.result()

    def pose_msg(values):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(values[0]), float(values[1])
        msg.pose.orientation.z = math.sin(float(values[2]) / 2.)
        msg.pose.orientation.w = math.cos(float(values[2]) / 2.)
        return msg

    plans = []
    current = None
    try:
        ready = node.create_client(GetState, "/planner_server/get_state")
        deadline = time.monotonic() + 90.
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Nav2 preview exited; inspect navigation_preview.log")
            rclpy.spin_once(node, timeout_sec=.1)
            if ready.service_is_ready():
                state = await_future(ready.call_async(GetState.Request()))
                if state.current_state.id == 3:
                    break
        else:
            raise TimeoutError("Nav2 planner did not activate")
        if not client.wait_for_server(timeout_sec=10.):
            raise RuntimeError("ComputePathThroughPoses action unavailable")

        points = route["coordinates"]
        sequence = ["START", "QR1", "C", "A", "B", "QR2", "LAB3", "QR1"]

        async def compute(source, goals):
            pose[:] = source
            request = ComputePathThroughPoses.Goal()
            request.start, request.goals = pose_msg(source), [pose_msg(g) for g in goals]
            request.use_start, request.planner_id = True, "GridBased"
            sent = await_future(client.send_goal_async(request))
            if not sent.accepted:
                return None
            result = await_future(sent.get_result_async(), 30.)
            path = result.result.path
            if result.status == 4 and path.poses and math.isfinite(vehicle["_footprint_clearance"].penalty(path_values(path))):
                return path
            return None

        def record(label, path, status):
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                         for a, b in zip(path, path[1:]))
            yaw_total = sum(abs(math.atan2(math.sin(b[2]-a[2]),
                                            math.cos(b[2]-a[2])))
                            for a, b in zip(path, path[1:]))
            directions = []
            for a, b in zip(path, path[1:]):
                dx, dy = b[0] - a[0], b[1] - a[1]
                if math.hypot(dx, dy) < 1e-5:
                    continue
                mid_yaw = a[2]
                directions.append("reverse" if dx * math.cos(mid_yaw)
                                  + dy * math.sin(mid_yaw) < 0. else "forward")
            reverse_distance = sum(math.dist(a[:2], b[:2]) for a,b in zip(path, path[1:])
                                   if (b[0]-a[0])*math.cos(a[2]) + (b[1]-a[1])*math.sin(a[2]) < 0.)
            plans.append({"segment": label, "status": status,
                          "length_m": length, "absolute_yaw_change_rad": yaw_total,
                          "reverse_distance_m": reverse_distance,
                          "directions": directions,
                          "poses": path})
        if args.after_c_retreat or args.a_staging:
            current = args.after_c_retreat or args.a_staging[:3]
            sequence = ["C", "A", "B"]
        else:
            record("START→QR1", [points["START"], points["QR1"]], "TASK_MANEUVER")
            current = departure or points["QR1"]
        for i in range(len(plans), len(sequence)-1):
            origin, target = sequence[i:i+2]
            successor = sequence[i+2] if i+2 < len(sequence) else None
            if args.a_staging and origin == "C":
                chosen = asyncio.run(pickup_final_reverse(compute, current, args.a_staging[3:],
                                                          points, vehicle, lambda: False))
            elif args.after_c_retreat and origin == "C":
                chosen = asyncio.run(short_pickup_path(compute, current, "B", points, vehicle,
                                                       lambda: False, after_retreat=True))
            else:
                chosen = asyncio.run(select_station_path(compute, current, origin, target,
                                                         "QR2" if args.after_c_retreat or args.a_staging else successor, points, vehicle))
            label = f"{origin}→{target}"
            if chosen is None:
                plans.append({"segment": label, "status": "NO_PATH", "poses": []})
                break
            path = path_values(chosen[1])
            record(label, path, 4)
            current = path[-1]

        report = {"mode": "stationary isolated Nav2 preview; Reeds-Shepp candidate",
                  "physical_motion": False, "camera_or_task_nodes": False,
                  "planner_allow_reversing": True, "sequence": sequence,
                  "measured_qr1_departure": departure,
                  "after_c_retreat": args.after_c_retreat,
                  "a_staging": args.a_staging,
                  "waypoints": {name: [float(v) for v in values]
                               for name, values in points.items()},
                  "passed": len(plans) == len(sequence)-1 and all(item["status"] in (4, "TASK_MANEUVER")
                                for item in plans), "plans": plans}
        (output / "global_plan.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps({"output": str(output), "passed": report["passed"],
                          "segments": [{k: item[k] for k in item if k != "poses"}
                                       for item in plans]}, indent=2), flush=True)
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=15)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
            except Exception:
                pass
        nav_log.close()
        Path(profile).unlink(missing_ok=True)


if __name__ == "__main__":
    main()
