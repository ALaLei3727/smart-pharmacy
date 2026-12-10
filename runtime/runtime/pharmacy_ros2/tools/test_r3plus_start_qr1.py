#!/usr/bin/env python3
"""Bounded physical route checks without perception or pharmacy task nodes."""
# 分段测试 R3 PLUS 的路线执行，用于单独排查定位、转向和跟踪问题。
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateThroughPoses
from nav_msgs.msg import Odometry, Path as NavPath
from nav2_msgs.srv import GetCostmap
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from std_srvs.srv import Trigger
import yaml
from pharmacy_ros2.goal_approach import approach_poses


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--confirmed-at-start", action="store_true",
                        help="Initialize AMCL from --start-point after confirming the physical pose")
    parser.add_argument("--start-point", default="START",
                        help="Confirmed physical route point used to initialize AMCL (default START)")
    parser.add_argument("--start-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                        help="Use the exact last measured map pose instead of the route point")
    parser.add_argument("--target", default="QR1",
                        help="Single route point to navigate to (default QR1)")
    parser.add_argument("--entry-yaw", type=float, default=None,
                        help="Override direct goal entry heading in radians")
    parser.add_argument("--offset-x", type=float, default=0.0,
                        help="Temporary target X offset for physical clearance checks")
    parser.add_argument("--offset-y", type=float, default=0.0,
                        help="Temporary target Y offset for physical clearance checks")
    parser.add_argument("--footprint-padding", type=float, default=None,
                        help="Temporary collision clearance for this test only, in meters")
    parser.add_argument("--c-to-a", action="store_true",
                        help="Test the task's guarded 0.30m reverse departure and fixed C->A corridor")
    parser.add_argument("--full-route", action="store_true",
                        help="Run fixed no-vision fallback loop: QR1,C,A,B,QR2,LAB3,QR1")
    parser.add_argument("--allow-reversing", action="store_true",
                        help="Enable Reeds-Shepp planning for this physical test only")
    parser.add_argument("--preflight-only", action="store_true",
                        help="Start sensors/navigation, report the live start costmap, and stop without moving")
    args = parser.parse_args()
    root = Path.home() / "pharmacy_ros2"
    route = yaml.safe_load((root / "config/route.yaml").read_text())
    vehicle = yaml.safe_load((root / "config/vehicle.yaml").read_text())
    points = route["coordinates"]
    route_name = ("r3plus_full_route" if args.full_route else
                  "r3plus_%s_to_%s" % (args.start_point.lower(), args.target.lower()))
    output = root / "logs" / (route_name + "_" + time.strftime("%Y%m%d_%H%M%S"))
    output.mkdir(parents=True, exist_ok=False)
    test_vehicle = dict(vehicle)
    test_vehicle["max_speed"] = 0.12
    test_vehicle["max_reverse_speed"] = 0.12
    if args.footprint_padding is not None:
        if not 0.03 <= args.footprint_padding <= 0.05:
            raise ValueError("Physical test collision clearance must stay within 3-5 cm")
        test_vehicle["footprint_padding"] = args.footprint_padding
    if args.allow_reversing:
        test_vehicle["planner_allow_reversing"] = True
    test_vehicle_path = output / "vehicle_test.yaml"
    test_vehicle_path.write_text(yaml.safe_dump(test_vehicle, sort_keys=False))
    map_path = root / "maps/competition.yaml"
    serial = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C2C058772-if00"
    processes, logs = [], []
    rclpy.init()
    node = rclpy.create_node("r3plus_start_qr1_test")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    zero_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    action = ActionClient(node, NavigateThroughPoses, "/navigate_through_poses")
    state_clients = {
        name: node.create_client(GetState, "/" + name + "/get_state")
        for name in ("map_server", "amcl", "planner_server", "controller_server",
                     "bt_navigator", "behavior_server", "local_costmap", "global_costmap")
    }
    states, state_requests, state_requested_at = {}, {}, {}
    latest, received = {}, {}
    latest_scan = [None]
    plan_count = [0]
    current_target = [None]
    recorded_plans = []
    mission_state = [None]
    mission_history = []
    arrival_events = []
    mission_process = [None]
    telemetry = (output / "telemetry.jsonl").open("w", buffering=1)
    plan_log = (output / "plan.json").open("w", buffering=1)

    def record_pose():
        try:
            tr = buffer.lookup_transform("map", "base_link", Time())
        except Exception:
            return None
        q = tr.transform.rotation
        pose = [tr.transform.translation.x, tr.transform.translation.y,
                2 * math.atan2(q.z, q.w)]
        telemetry.write(json.dumps({"t": time.time(), "type": "map_pose", "pose": pose}) + "\n")
        return pose

    def record(topic, data):
        telemetry.write(json.dumps({"t": time.time(), "type": topic, "data": data}) + "\n")

    def callback(topic):
        def receive(msg):
            received[topic] = time.monotonic()
            if isinstance(msg, Odometry):
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                data = {"x": p.x, "y": p.y, "yaw": 2 * math.atan2(q.z, q.w),
                        "v": msg.twist.twist.linear.x, "w": msg.twist.twist.angular.z}
            elif isinstance(msg, PoseWithCovarianceStamped):
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                data = {"x": p.x, "y": p.y, "yaw": 2 * math.atan2(q.z, q.w)}
            elif isinstance(msg, Twist):
                data = {"v": msg.linear.x, "w": msg.angular.z}
            elif isinstance(msg, String):
                try:
                    data = json.loads(msg.data)
                except ValueError:
                    data = msg.data
                if topic == "mission_state" and isinstance(data, dict):
                    if data != mission_state[0]:
                        mission_state[0] = data
                        mission_history.append({"t": time.time(), **data})
                    position = data.get("position")
                    if position and (not arrival_events
                                     or arrival_events[-1]["target"] != position):
                        try:
                            pose = record_pose()
                            target = points[position]
                            error = (math.hypot(pose[0] - target[0], pose[1] - target[1])
                                     if pose else None)
                        except (KeyError, TypeError):
                            pose, error = None, None
                        arrival_events.append({"target": position, "pose": pose,
                                               "position_error_m": error})
            elif isinstance(msg, LaserScan):
                latest_scan[0] = msg
                valid = [r for r in msg.ranges if math.isfinite(r) and r > 0.]
                data = {"frame": msg.header.frame_id, "count": len(msg.ranges),
                        "min_range": min(valid) if valid else None}
            elif isinstance(msg, NavPath):
                data = [[p.pose.position.x, p.pose.position.y,
                         2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)]
                        for p in msg.poses]
                plan_count[0] += 1
                recorded_plans.append({"target": current_target[0], "poses": data})
                plan_log.seek(0)
                json.dump({"count": plan_count[0], "plans": recorded_plans}, plan_log)
                plan_log.truncate()
            else:
                data = None
            latest[topic] = data
            if data is not None and not isinstance(msg, NavPath):
                record(topic, data)
        return receive

    subscriptions = [
        node.create_subscription(LaserScan, "/scan", callback("scan"), qos_profile_sensor_data),
        node.create_subscription(Odometry, "/odom", callback("odom"), qos_profile_sensor_data),
        node.create_subscription(Twist, "/cmd_vel", callback("cmd"), 10),
        node.create_subscription(String, "/pharmacy/chassis_feedback", callback("chassis"), 10),
        node.create_subscription(String, "/pharmacy/state", callback("mission_state"), 10),
        node.create_subscription(NavPath, "/plan", callback("plan"), 10),
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                 callback("amcl_pose"), 10),
    ]

    def spin(seconds=0.05):
        rclpy.spin_once(node, timeout_sec=seconds)
        if any(p.poll() is not None for p in processes):
            raise RuntimeError("A navigation/driver launch process exited; inspect launch logs")
        now = time.monotonic()
        for name, client in state_clients.items():
            future = state_requests.get(name)
            if future is not None and future.done():
                try:
                    states[name] = future.result().current_state.label
                except Exception:
                    states[name] = "unavailable"
                state_requests.pop(name, None)
            if (name not in state_requests and client.service_is_ready()
                    and now - state_requested_at.get(name, 0.0) >= 1.0):
                state_requests[name] = client.call_async(GetState.Request())
                state_requested_at[name] = now

    def start(launch, name, args):
        log = (output / (name + ".log")).open("w")
        logs.append(log)
        process = subprocess.Popen(["ros2", "launch", "pharmacy_ros2", launch, *args],
                                   stdin=subprocess.DEVNULL, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)

    goal_handle = None
    status = "ERROR"
    detail = ""
    final_pose = None
    goal_sent = False
    started = time.monotonic()
    try:
        cmdline = subprocess.check_output(["ps", "-eo", "args"], text=True)
        if any(s in cmdline for s in ("c30d_driver_node", "lslidar_driver_node", "autonomous.launch.py")):
            raise RuntimeError("Existing chassis/lidar/task process found; refusing duplicate startup")
        start("c30d.launch.py", "chassis", [
            "chassis_enabled:=true", "chassis_port:=" + serial,
            "vehicle_file:=" + str(test_vehicle_path),
            "feedback_required:=true", "use_laser_odometry:=false",
        ])
        start("lidar.launch.py", "lidar", [])
        start("navigation.launch.py", "navigation", [
            "preview:=false", "localization:=true", "localization_only:=false",
            "map:=" + str(map_path),
            "vehicle_file:=" + str(test_vehicle_path),
        ])
        deadline = time.monotonic() + 90
        ready_since = None
        pose_seeded = False
        if args.start_point not in points or args.target not in points:
            raise ValueError("Unknown start point or target")
        start_xy = (tuple(args.start_pose[:2]) if args.start_pose else
                    tuple(map(float, points[args.start_point][:2])))
        start_yaw = (args.start_pose[2] if args.start_pose else
                     float(points[args.start_point][2]))

        def submit_confirmed_start_pose():
            seed_time = Time(
                nanoseconds=max(1, node.get_clock().now().nanoseconds - 250_000_000),
                clock_type=node.get_clock().clock_type)
            if not buffer.can_transform("odom", "base_link", seed_time):
                return False
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = seed_time.to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = start_xy
            msg.pose.pose.orientation.z = math.sin(start_yaw / 2)
            msg.pose.pose.orientation.w = math.cos(start_yaw / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = .04
            msg.pose.covariance[35] = .0685
            initial_pub.publish(msg)
            return True

        localization_error = "No map->base_link localization; initialize AMCL at the confirmed route point"
        while time.monotonic() < deadline:
            spin()
            now = time.monotonic()
            if (args.confirmed_at_start and not pose_seeded
                    and states.get("amcl") == "active"
                    and now - received.get("scan", 0) < 1.0
                    and now - received.get("odom", 0) < 1.0
                    and buffer.can_transform("odom", "base_link", Time())
                    and initial_pub.get_subscription_count() > 0):
                if submit_confirmed_start_pose():
                    pose_seeded = True
                    node.get_logger().info(
                        "AMCL START pose submitted with 250 ms TF-history margin; "
                        "waiting for fresh map TF")
                else:
                    localization_error = "Waiting for 250 ms of odom->base_link TF history"
            map_pose = None
            map_tf_fresh = False
            if buffer.can_transform("map", "base_link", Time()):
                map_transform = buffer.lookup_transform("map", "base_link", Time())
                map_tf_age = (node.get_clock().now().nanoseconds
                              - Time.from_msg(map_transform.header.stamp).nanoseconds) / 1e9
                map_tf_fresh = -.1 <= map_tf_age < .75
                map_pose = record_pose()
                dx = map_pose[0] - start_xy[0]
                dy = map_pose[1] - start_xy[1]
                yaw_error = math.atan2(math.sin(map_pose[2] - start_yaw),
                                       math.cos(map_pose[2] - start_yaw))
                xy_error = math.hypot(dx, dy)
                localization_error = ("Localized pose is %.3f m and %.1f deg from %s; "
                                      "move vehicle there and initialize AMCL" %
                                      (xy_error, math.degrees(yaw_error), args.start_point))
            chassis_ready = (isinstance(latest.get("chassis"), dict)
                             and latest["chassis"].get("gyro_ready") is True)
            navigation_active = all(states.get(name) == "active" for name in
                                    ("map_server", "amcl", "planner_server",
                                     "controller_server", "bt_navigator"))
            at_start = (map_pose is not None and xy_error <= 0.20
                        and abs(yaw_error) <= math.radians(20))
            ready = (at_start and latest.get("scan") is not None and latest.get("odom") is not None
                     and chassis_ready and map_tf_fresh
                     and navigation_active
                     and action.wait_for_server(timeout_sec=0.1))
            if ready:
                ready_since = ready_since or now
                if now - ready_since >= 4.0:
                    break
            else:
                ready_since = None
        else:
            raise RuntimeError("Navigation preflight timeout: " + localization_error)

        if args.full_route:
            targets = ["QR1", "C", "A", "B", "QR2", "LAB3", "QR1"]
            leg_results = []
            current_target[0] = "MISSION"
            task_log = (output / "task.log").open("w")
            logs.append(task_log)
            task_command = [
                "ros2", "run", "pharmacy_ros2", "task_state_node", "--ros-args",
                "-p", "route_file:=" + str(root / "config/route.yaml"),
                "-p", "vehicle_file:=" + str(test_vehicle_path),
                "-p", "laps:=1", "-p", "qr1_timeout:=5.0",
                "-p", "command_topic:=/cmd_vel",
            ]
            mission_process[0] = subprocess.Popen(
                task_command, stdin=subprocess.DEVNULL, stdout=task_log,
                stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(mission_process[0])
            start_service = node.create_client(Trigger, "/pharmacy/start")
            mission_started = False
            try:
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline and (
                        not start_service.service_is_ready()
                        or (mission_state[0] or {}).get("state") != "IDLE"):
                    spin(.1)
                if not start_service.service_is_ready():
                    raise RuntimeError("No-vision task node did not provide /pharmacy/start")
                if (mission_state[0] or {}).get("state") != "IDLE":
                    raise RuntimeError("No-vision task node did not publish its idle state")
                if any(time.monotonic() - received.get(k, 0) > 1.5
                       for k in ("scan", "odom", "chassis")):
                    raise RuntimeError("Sensors or chassis feedback stale before mission start")
                if args.confirmed_at_start:
                    fresh_at_start = False
                    refresh_deadline = time.monotonic() + 5.0
                    last_refresh = 0.0
                    while time.monotonic() < refresh_deadline:
                        if time.monotonic() - last_refresh >= .5:
                            if submit_confirmed_start_pose():
                                last_refresh = time.monotonic()
                        spin(.05)
                        try:
                            current_tf = buffer.lookup_transform(
                                "map", "base_link", Time())
                            age = (node.get_clock().now().nanoseconds
                                   - Time.from_msg(current_tf.header.stamp).nanoseconds) / 1e9
                            current = record_pose()
                            if (-.1 <= age < .65 and current is not None
                                    and math.hypot(current[0] - start_xy[0],
                                                   current[1] - start_xy[1]) <= .20):
                                fresh_at_start = True
                                break
                        except Exception:
                            pass
                    if not fresh_at_start:
                        raise RuntimeError(
                            "AMCL map localization is not fresh at confirmed START; "
                            "mission not started")
                response = None
                start_deadline = time.monotonic() + 30.0
                while time.monotonic() < start_deadline:
                    response_future = start_service.call_async(Trigger.Request())
                    rclpy.spin_until_future_complete(node, response_future, timeout_sec=25)
                    if not response_future.done():
                        raise RuntimeError("Task start service timed out")
                    response = response_future.result()
                    if response.success:
                        break
                    if (response.message != "No map -> base_link localization"
                            and not response.message.startswith("Map localization is stale")):
                        raise RuntimeError("Task start rejected: " + response.message)
                    if args.confirmed_at_start:
                        submit_confirmed_start_pose()
                    spin(.2)
                if response is None or not response.success:
                    raise RuntimeError("Task start rejected: " +
                                       (response.message if response else "service timeout"))
                mission_started = goal_sent = True
                deadline = time.monotonic() + 420
                while time.monotonic() < deadline:
                    spin(.05)
                    now = time.monotonic()
                    if any(now - received.get(k, 0) > 1.5
                           for k in ("scan", "odom", "chassis")):
                        raise RuntimeError("Stale lidar/odometry/chassis feedback during mission")
                    final_pose = record_pose()
                    state = mission_state[0] or {}
                    if state.get("state") in ("DONE", "ERROR", "STOPPED"):
                        if state.get("state") == "DONE" and state.get("laps") == 1:
                            break
                        raise RuntimeError("No-vision mission ended in state " +
                                           json.dumps(state, ensure_ascii=False))
                else:
                    raise RuntimeError("No-vision mission exceeded 420-second limit")
                expected = targets
                observed = [event["target"] for event in arrival_events]
                cursor = 0
                for target in observed:
                    if cursor < len(expected) and target == expected[cursor]:
                        cursor += 1
                if cursor != len(expected):
                    raise RuntimeError("Mission DONE without the expected fallback route; arrivals=" +
                                       str(observed))
                if any(event["position_error_m"] is None or
                       event["position_error_m"] > .18 for event in arrival_events
                       if event["target"] in expected):
                    raise RuntimeError("One or more task point arrival errors exceeded 0.18m")
                status = "PASS"
                detail = "No perception nodes; task fallback CAB to LAB3 completed one loop"
            finally:
                if mission_started and (mission_state[0] or {}).get("state") != "DONE":
                    try:
                        stop_service = node.create_client(Trigger, "/pharmacy/stop")
                        if stop_service.wait_for_service(timeout_sec=1):
                            stopped = stop_service.call_async(Trigger.Request())
                            rclpy.spin_until_future_complete(node, stopped, timeout_sec=2)
                        node.destroy_client(stop_service)
                    except Exception:
                        pass
                node.destroy_client(start_service)
        elif args.preflight_only:
            costmap_client = node.create_client(GetCostmap, "/global_costmap/get_costmap")
            if not costmap_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError("Global costmap service unavailable")
            future = costmap_client.call_async(GetCostmap.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            if not future.done():
                raise RuntimeError("Global costmap request timed out")
            costmap = future.result().map
            pose = record_pose()
            meta = costmap.metadata
            ix = int((pose[0] - meta.origin.position.x) / meta.resolution)
            iy = int((pose[1] - meta.origin.position.y) / meta.resolution)
            heading = pose[2]
            c, s = math.cos(heading), math.sin(heading)
            padding = float(test_vehicle.get("footprint_padding", .04))
            footprint_cells = []
            for dy in range(-12, 13):
                for dx in range(-12, 13):
                    wx = meta.origin.position.x + (ix + dx + .5) * meta.resolution
                    wy = meta.origin.position.y + (iy + dy + .5) * meta.resolution
                    rx, ry = wx - pose[0], wy - pose[1]
                    local_x, local_y = c * rx + s * ry, -s * rx + c * ry
                    if abs(local_x) <= .1425 + padding and abs(local_y) <= .105 + padding:
                        index = (iy + dy) * meta.size_x + ix + dx
                        footprint_cells.append((int(costmap.data[index]),
                                                round(local_x, 3), round(local_y, 3)))
            footprint_max = max((cell[0] for cell in footprint_cells), default=-1)
            footprint_lethal = [cell for cell in footprint_cells if cell[0] >= 253]
            target = points[args.target]
            source = points[args.start_point]
            target_yaw = math.atan2(float(target[1]) - float(source[1]),
                                    float(target[0]) - float(source[0]))
            entry = (float(target[0]) - .18 * math.cos(target_yaw),
                     float(target[1]) - .18 * math.sin(target_yaw))
            ex = int((entry[0] - meta.origin.position.x) / meta.resolution)
            ey = int((entry[1] - meta.origin.position.y) / meta.resolution)
            entry_cost = (int(costmap.data[ey * meta.size_x + ex])
                          if 0 <= ex < meta.size_x and 0 <= ey < meta.size_y else -1)
            cx = int((float(target[0]) - meta.origin.position.x) / meta.resolution)
            cy = int((float(target[1]) - meta.origin.position.y) / meta.resolution)
            c_cost = (int(costmap.data[cy * meta.size_x + cx])
                      if 0 <= cx < meta.size_x and 0 <= cy < meta.size_y else -1)
            c_window = []
            for dy in range(-30, 31):
                row = []
                for dx in range(-30, 31):
                    x, y = cx + dx, cy + dy
                    row.append(int(costmap.data[y * meta.size_x + x])
                               if 0 <= x < meta.size_x and 0 <= y < meta.size_y else -1)
                c_window.append(row)
            scan_points = []
            scan = latest_scan[0]
            if scan is not None and buffer.can_transform(
                    "map", scan.header.frame_id, Time()):
                laser_tf = buffer.lookup_transform("map", scan.header.frame_id, Time())
                tr = laser_tf.transform.translation
                q = laser_tf.transform.rotation
                laser_yaw = 2.0 * math.atan2(q.z, q.w)
                for index, distance in enumerate(scan.ranges):
                    if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
                        continue
                    angle = laser_yaw + scan.angle_min + index * scan.angle_increment
                    px = tr.x + distance * math.cos(angle)
                    py = tr.y + distance * math.sin(angle)
                    if math.hypot(px - float(target[0]), py - float(target[1])) <= .75:
                        scan_points.append([round(px, 3), round(py, 3), round(distance, 3)])
            zone_probe = {
                "resolution": meta.resolution,
                "origin": [meta.origin.position.x, meta.origin.position.y],
                "center_xy": [float(target[0]), float(target[1])],
                "center_cost": c_cost,
                "grid_center_index": [cx, cy],
                "window_radius_cells": 30,
                "costmap_window": c_window,
                "transformed_scan_points_near_c_xy_range": scan_points,
            }
            front_values = []
            if scan is not None:
                front_values = [distance for index, distance in enumerate(scan.ranges)
                                if abs(math.atan2(math.sin(scan.angle_min + index * scan.angle_increment),
                                                  math.cos(scan.angle_min + index * scan.angle_increment))) < .35
                                and math.isfinite(distance)
                                and scan.range_min < distance < scan.range_max]
            zone_probe = {
                **zone_probe,
                "front_clearance_from_laser": min(front_values) if front_values else 0.0,
            }
            (output / (args.target.lower() + "_zone_probe.json")).write_text(
                json.dumps(zone_probe, indent=2), encoding="utf-8")
            planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
            candidate_plans = []
            c_goal_plans = []
            if planner.wait_for_server(timeout_sec=5.0):
                start_pose = PoseStamped()
                start_pose.header.frame_id = "map"
                start_pose.header.stamp = node.get_clock().now().to_msg()
                start_pose.pose.position.x, start_pose.pose.position.y = pose[:2]
                start_pose.pose.orientation.z = math.sin(pose[2] / 2.0)
                start_pose.pose.orientation.w = math.cos(pose[2] / 2.0)
                for yaw in (0.7, 0.95, 1.2, 1.45, 1.7, 1.95, 2.2):
                    goal_pose = PoseStamped()
                    goal_pose.header.frame_id = "map"
                    goal_pose.header.stamp = node.get_clock().now().to_msg()
                    goal_pose.pose.position.x = float(target[0]) - .18 * math.cos(yaw)
                    goal_pose.pose.position.y = float(target[1]) - .18 * math.sin(yaw)
                    goal_pose.pose.orientation.z = math.sin(yaw / 2.0)
                    goal_pose.pose.orientation.w = math.cos(yaw / 2.0)
                    request = ComputePathToPose.Goal()
                    request.start, request.goal = start_pose, goal_pose
                    request.use_start, request.planner_id = True, "GridBased"
                    result_future = planner.send_goal_async(request)
                    rclpy.spin_until_future_complete(node, result_future, timeout_sec=8.0)
                    if not result_future.done():
                        raise TimeoutError("Candidate path goal acceptance timed out")
                    result = result_future.result()
                    if result.accepted:
                        path_future = result.get_result_async()
                        rclpy.spin_until_future_complete(node, path_future, timeout_sec=8.0)
                        if not path_future.done():
                            raise TimeoutError("Candidate path computation timed out")
                        planned = path_future.result()
                        path = planned.result.path.poses
                        candidate_plans.append({"entry_yaw_rad": yaw,
                                                "status": planned.status,
                                                "path_poses": len(path)})
                    else:
                        candidate_plans.append({"entry_yaw_rad": yaw,
                                                "status": "rejected", "path_poses": 0})
                    goal_pose.pose.position.x = float(target[0])
                    goal_pose.pose.position.y = float(target[1])
                    goal_pose.pose.orientation.z = math.sin(yaw / 2.0)
                    goal_pose.pose.orientation.w = math.cos(yaw / 2.0)
                    request.goal = goal_pose
                    result_future = planner.send_goal_async(request)
                    rclpy.spin_until_future_complete(node, result_future, timeout_sec=8.0)
                    if result_future.done() and result_future.result().accepted:
                        path_future = result_future.result().get_result_async()
                        rclpy.spin_until_future_complete(node, path_future, timeout_sec=8.0)
                        path = path_future.result().result.path.poses if path_future.done() else []
                        c_goal_plans.append({"goal_yaw_rad": yaw,
                                             "status": path_future.result().status if path_future.done() else "timeout",
                                             "path_poses": len(path)})
                    else:
                        c_goal_plans.append({"goal_yaw_rad": yaw,
                                             "status": "rejected_or_timeout", "path_poses": 0})
                planner.destroy()
            rows = []
            for dy in range(-12, 13):
                row = []
                for dx in range(-12, 13):
                    x, y = ix + dx, iy + dy
                    row.append(int(costmap.data[y * meta.size_x + x])
                               if 0 <= x < meta.size_x and 0 <= y < meta.size_y else -1)
                rows.append(row)
            center = rows[12][12]
            status = "PASS" if center < 253 else "ERROR"
            detail = "Start costmap center=%d; 25x25 local cost window recorded" % center
            print(json.dumps({"costmap_resolution": meta.resolution,
                              "costmap_origin": [meta.origin.position.x,
                                                 meta.origin.position.y],
                              "robot_pose": pose, "robot_cell": [ix, iy],
                              "robot_cell_cost": center,
                              "footprint_max_cost_with_padding": footprint_max,
                              "lethal_footprint_cell_count": len(footprint_lethal),
                              "lethal_footprint_cells_local_xy": footprint_lethal,
                              "goal_entry_pose_xy": entry,
                              "goal_entry_center_cost": entry_cost,
                              "goal_center_cost": c_cost,
                              "entry_candidate_paths": candidate_plans,
                              "goal_candidate_paths": c_goal_plans},
                             indent=2), flush=True)
            node.destroy_client(costmap_client)
        else:
            target = args.target
            if args.c_to_a and target != "A":
                raise ValueError("--c-to-a requires --target A")
            current_target[0] = target
            gx, gy, _ = map(float, points[target])
            gx += args.offset_x
            gy += args.offset_y
            current = record_pose()
            if current is None:
                raise RuntimeError("Map localization disappeared before " + target)
            if args.c_to_a:
                if any(time.monotonic() - received.get(k, 0.) > .75
                       for k in ("scan", "odom", "chassis")):
                    raise RuntimeError("Stale sensor or chassis feedback before C reverse departure")
                scan = latest_scan[0]
                def rear_clearance(scan_msg):
                    values = [distance for index, distance in enumerate(scan_msg.ranges)
                              if abs(abs(math.atan2(
                                  math.sin(scan_msg.angle_min + index * scan_msg.angle_increment),
                                  math.cos(scan_msg.angle_min + index * scan_msg.angle_increment)))
                                     - math.pi) < .45
                              and math.isfinite(distance)
                              and scan_msg.range_min < distance < scan_msg.range_max]
                    return min(values) if values else 0.
                clearance = rear_clearance(scan) if scan is not None else 0.
                if clearance < .54:
                    raise RuntimeError("C reverse blocked: rear lidar clearance %.3fm; need 0.54m" % clearance)
                reverse_started = time.monotonic()
                backward = lateral = 0.
                while backward < .30 and time.monotonic() - reverse_started < 8.0:
                    spin(.05)
                    now = time.monotonic()
                    if any(now - received.get(k, 0.) > .75
                           for k in ("scan", "odom", "chassis")):
                        raise RuntimeError("Sensor feedback became stale during C reverse departure")
                    pose_now = record_pose()
                    if pose_now is None:
                        raise RuntimeError("Localization lost during C reverse departure")
                    sx, sy, syaw = current
                    dx, dy = pose_now[0] - sx, pose_now[1] - sy
                    backward = -dx * math.cos(syaw) - dy * math.sin(syaw)
                    lateral = abs(-dx * math.sin(syaw) + dy * math.cos(syaw))
                    clearance = rear_clearance(latest_scan[0])
                    if clearance < .265 + max(0., backward):
                        raise RuntimeError("Stopping reverse: rear clearance %.3fm at %.3fm reverse" %
                                           (clearance, backward))
                    command = Twist()
                    command.linear.x = -.10
                    zero_pub.publish(command)
                zero_pub.publish(Twist())
                still_since = None
                stop_deadline = time.monotonic() + 3.0
                while time.monotonic() < stop_deadline:
                    spin(.05)
                    odom_data = latest.get("odom")
                    speed = (abs(odom_data["v"])
                             if isinstance(odom_data, dict) and "v" in odom_data
                             else float("inf"))
                    if speed < .02:
                        still_since = still_since or time.monotonic()
                        if time.monotonic() - still_since >= .45:
                            break
                    else:
                        still_since = None
                else:
                    raise RuntimeError("C reverse departure failed to stop before forward navigation")
                if backward < .30 or lateral >= .10:
                    raise RuntimeError("C reverse departure incomplete: %.3fm back, %.3fm lateral" %
                                       (backward, lateral))
            entry_yaw = (args.entry_yaw if args.entry_yaw is not None else
                         math.atan2(gy - current[1], gx - current[0]))
            goal_poses = []
            if args.c_to_a:
                waypoint_data = [(1.35, 2.46, math.pi / 2.0),
                                 (1.02, 2.63, math.pi),
                                 (.76, 2.766, math.pi),
                                 (float(points["A"][0]), float(points["A"][1]), math.pi)]
            else:
                waypoint_data = approach_poses(
                    [gx, gy, float(points[target][2])], entry_yaw=entry_yaw)
            for px, py, yaw in waypoint_data:
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.header.stamp = node.get_clock().now().to_msg()
                pose.pose.position.x, pose.pose.position.y = px, py
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
                goal_poses.append(pose)
            send = action.send_goal_async(NavigateThroughPoses.Goal(poses=goal_poses))
            rclpy.spin_until_future_complete(node, send, timeout_sec=10)
            if not send.done() or not send.result().accepted:
                raise RuntimeError("Nav2 rejected target " + target)
            goal_handle = send.result()
            goal_sent = True
            result_future = goal_handle.get_result_async()
            deadline = time.monotonic() + 60
            while time.monotonic() < deadline and not result_future.done():
                spin(.05)
                now = time.monotonic()
                if any(now - received.get(k, 0) > 1.5 for k in ("scan", "odom", "chassis")):
                    raise RuntimeError("Stale lidar/odometry/chassis feedback at QR1")
                record_pose()
            if not result_future.done():
                raise RuntimeError("START->QR1 goal exceeded 60-second limit")
            wrapped = result_future.result()
            final_pose = record_pose()
            error = math.hypot(final_pose[0] - gx, final_pose[1] - gy) if final_pose else None
            leg_results = [{"target": target, "goal_status": wrapped.status,
                            "position_error_m": error, "final_pose": final_pose}]
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or error is None or error > .18:
                raise RuntimeError("START->QR1 goal failed acceptance checks")
            status = "PASS"
            detail = "Nav2 reached QR1; only START->QR1 was commanded"
    except Exception as exc:
        detail = str(exc)
        if goal_handle is not None:
            try:
                cancel = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=3)
            except Exception:
                pass
    finally:
        if goal_handle is not None:
            try:
                cancel = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=2)
            except Exception:
                pass
        if mission_process[0] is not None and mission_process[0].poll() is None:
            try:
                os.killpg(mission_process[0].pid, signal.SIGINT)
                mission_process[0].wait(timeout=3)
            except Exception:
                pass
        # Stop Nav2 before sending final zero commands to the chassis.
        if len(processes) >= 3 and processes[2].poll() is None:
            try:
                os.killpg(processes[2].pid, signal.SIGINT)
                processes[2].wait(timeout=4)
            except Exception:
                pass
        for _ in range(20):
            zero_pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=.02)
        for process in reversed(processes):
            for sig, wait_s in ((signal.SIGINT, 8), (signal.SIGTERM, 2),
                                (signal.SIGKILL, 1)):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    process.wait(timeout=wait_s)
                except subprocess.TimeoutExpired:
                    continue
                try:
                    os.killpg(process.pid, 0)
                except ProcessLookupError:
                    break
        final_pose = final_pose or record_pose()
        distance = None
        if final_pose:
            distance = math.hypot(final_pose[0] - float(points["QR1"][0]),
                                  final_pose[1] - float(points["QR1"][1]))
        last_target = current_target[0] or "QR1"
        summary_target = (last_target if last_target in points else
                          arrival_events[-1]["target"] if arrival_events else "START")
        summary = {"status": status, "detail": detail, "elapsed_s": time.monotonic() - started,
                   "route": targets if "targets" in locals() else ["QR1"],
                   "target": summary_target, "target_pose": points[summary_target],
                   "leg_results": leg_results if "leg_results" in locals() else [],
                   "mission_states": mission_history if args.full_route else [],
                   "arrival_events": arrival_events if args.full_route else [],
                   "goal_accepted": goal_sent,
                   "controller_speed_limit_mps": test_vehicle["max_speed"],
                   "final_map_pose": final_pose, "target_position_error_m": distance,
                   "last_command": latest.get("cmd"), "last_chassis_feedback": latest.get("chassis"),
                   "plan_updates": plan_count[0], "log_directory": str(output)}
        (output / "summary.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2), flush=True)
        for log in logs:
            log.close()
        telemetry.close()
        plan_log.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if status == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
