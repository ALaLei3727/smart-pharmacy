"""Real Nav2/task-node integration against an isolated kinematic test plant.

No serial driver, physical /cmd_vel, camera or lidar process is started.
Mission and fixed-path runs model localization feedback. Isolated edges use
ideal poses. Fixed-path runs can also use recorded TF or run AMCL on synthetic scans.
"""
import argparse
import ast
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = os.environ.get("PHARMACY_SIM_DOMAIN_ID", "84")
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ.setdefault("CYCLONEDDS_URI", "<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>")

import numpy as np
from PIL import Image
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses, FollowPath
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry, Path as NavPath, OccupancyGrid
from rclpy.action import ActionClient
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from pharmacy_ros2.simulation_core import AckermannPlant, LocalizationResponse
from pharmacy_ros2.goal_approach import approach_poses, departure_pose
from pharmacy_ros2.task_core import VALID_SAMPLES
from pharmacy_ros2.station_plan import path_values, tracking_profile


def main():
    # 用运动学模型提供反馈，检查 Nav2 与任务节点的交互。模型精度决定轨迹的参考价值。
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("edges", "mission", "lab_return", "fixed_path"), default="edges")
    parser.add_argument("--recorded-path", type=Path, help="Recorded map path and starting pose for fixed_path")
    parser.add_argument("--amcl", action="store_true", help="Use live AMCL with model-generated scans and encoder odometry")
    parser.add_argument("--recorded-tf", action="store_true", help="Replay recorded localization in fixed_path for comparison")
    parser.add_argument("--speedup", type=float, default=1.0)
    parser.add_argument("--laps", type=int, choices=range(1, 101))
    parser.add_argument("--lab", type=int, choices=range(1, 5), default=3)
    parser.add_argument("--samples", choices=sorted(VALID_SAMPLES), default="ABC")
    parser.add_argument("--timeout", type=float, default=70)
    parser.add_argument("--stability", action="store_true", help="Check complete laps without the competition deadline")
    parser.add_argument("--lap-limit", type=float, help="Maximum QR1-to-QR1 seconds for each completed mission lap")
    parser.add_argument("--report-dir", type=Path, help="New directory for this run's log, report and trace")
    parser.add_argument("--edge", help="Test one directed connection, e.g. C:A")
    parser.add_argument("--a-to-b-start", type=float, nargs=3, metavar=("X", "Y", "YAW"),
                        help="Test A -> B from a measured stop pose with the mission controller")
    parser.add_argument("--simulation-fit", type=Path, help="Override the bundled R3 PLUS simulation profile")
    args = parser.parse_args()
    if args.lap_limit is not None and (args.mode != "mission" or not 0 < args.lap_limit < float("inf")):
        parser.error("--lap-limit requires mission mode and a positive finite limit")
    if args.stability and args.mode != "mission":
        parser.error("--stability requires --mode mission")
    if args.mode == "lab_return" and not args.amcl:
        parser.error("lab_return requires --amcl")
    if (args.mode == "fixed_path") != bool(args.recorded_path):
        parser.error("fixed_path requires --recorded-path")
    if args.amcl and args.mode == "edges":
        parser.error("--amcl supports fixed_path and mission")
    if args.a_to_b_start is not None and (args.mode != "mission" or not args.amcl
                                        or not all(map(math.isfinite, args.a_to_b_start))):
        parser.error("--a-to-b-start requires mission mode, AMCL and a finite pose")
    fixture = json.loads(args.recorded_path.read_text(encoding="utf8")) if args.recorded_path else None
    if args.recorded_tf and (not fixture or args.amcl):
        parser.error("--recorded-tf requires fixed_path without --amcl")
    modeled_pose = args.mode in ("mission", "fixed_path") and not (args.recorded_tf or args.amcl)
    if not 0 < args.speedup <= 4:
        parser.error("speedup must be in (0,4]")
    project = Path(__file__).resolve().parents[1]
    route = yaml.safe_load((project / "config/route.yaml").read_text())
    vehicle = yaml.safe_load((project / "config/vehicle.yaml").read_text())
    metadata = yaml.safe_load((project / "maps/competition.yaml").read_text())
    image = np.asarray(Image.open(project / "maps" / metadata["image"]).convert("L"))
    probability = image.astype(float) / 255
    if not metadata.get("negate", 0):
        probability = 1 - probability
    # Unknown space is not assumed traversable.
    occupied = probability >= metadata["free_thresh"]
    reflective = probability > metadata["occupied_thresh"]
    resolution, origin = metadata["resolution"], metadata["origin"]
    footprint = np.array(ast.literal_eval(vehicle["footprint"]), dtype=float)
    # Sample the entire convex footprint, not only its corners.
    xs = np.arange(footprint[:, 0].min(), footprint[:, 0].max()+.005, resolution/2)
    ys = np.arange(footprint[:, 1].min(), footprint[:, 1].max()+.005, resolution/2)
    gx, gy = np.meshgrid(xs, ys)
    body = np.column_stack((gx.ravel(), gy.ravel()))
    inside = np.ones(len(body), dtype=bool)
    crosses = []
    for a, b in zip(footprint, np.roll(footprint, -1, axis=0)):
        crosses.append((b[0]-a[0])*(body[:, 1]-a[1]) - (b[1]-a[1])*(body[:, 0]-a[0]))
    crosses = np.array(crosses)
    inside = np.all(crosses >= -1e-9, axis=0) | np.all(crosses <= 1e-9, axis=0)
    body = body[inside]

    def blocked(wx, wy, *, laser=False):
        ix = np.floor((wx-origin[0])/resolution).astype(int)
        iy = occupied.shape[0]-1-np.floor((wy-origin[1])/resolution).astype(int)
        valid = (ix >= 0) & (ix < occupied.shape[1]) & (iy >= 0) & (iy < occupied.shape[0])
        # 未知区域不可行驶，但地图边界和未知栅格本身不产生激光回波。
        result = np.full(ix.shape, not laser, dtype=bool)
        cells = reflective if laser else occupied
        result[valid] = cells[iy[valid], ix[valid]]
        return result

    points = route["coordinates"]
    start_name = "QR2" if args.mode == "lab_return" else "START"
    initial_estimate = fixture["start_pose"] if fixture else points[start_name]
    if args.a_to_b_start is not None:
        initial_estimate = args.a_to_b_start
    ground_start = fixture.get("ground_start", initial_estimate) if fixture else initial_estimate
    plant = AckermannPlant.for_navigation(vehicle, ground_start,
                                         project / "config", args.simulation_fit)
    if args.laps is not None:
        vehicle["competition_laps"] = args.laps
    odom_scale = vehicle.get("wheel_odometry_scale", 1.)
    report = {"model": "Ackermann kinematics + actual Nav2 and mission node",
              "physical_test": False, "ideal_localization": args.mode == "edges",
              "localization": "sensor_model" if modeled_pose else ("amcl" if args.amcl else ("recorded_tf" if fixture else "ideal")),
              "curvature_rate_assumption": plant.curvature_rate,
              "vehicle": plant.vehicle, "mode": args.mode, "edges": [], "ground_start":ground_start,
              "collision": None, "max_speed": 0, "max_angular_speed": 0,
              "max_acceleration": 0, "max_curvature": 0, "passed": False}
    report["actuator_response"] = {
        key: vehicle[key] for key in (
            "linear_response_delay", "linear_response_time_constant",
            "angular_response_delay", "angular_response_time_constant") if key in vehicle}
    output = args.report_dir or project
    if args.report_dir:
        output.mkdir(parents=True, exist_ok=False)
    log = (output / ("dynamic_%s.log" % args.mode)).open("w")
    processes = []
    rclpy.init()
    node = rclpy.create_node("isolated_dynamic_test")
    tf = TransformBroadcaster(node)
    if args.amcl:
        seed_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    if modeled_pose:
        sensor = LocalizationResponse(initial_estimate, project / "config")
        alignment = initial_estimate[2]-ground_start[2]
        sensor_c, sensor_s = math.cos(alignment), math.sin(alignment)
    odom = node.create_publisher(Odometry, "/odom", 10)
    scans = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    clock = node.create_publisher(Clock, "/clock", 10)
    qr = node.create_publisher(String, "/pharmacy/qr_task", 10)
    ocr = node.create_publisher(String, "/pharmacy/lab_wait", 10)
    velocity, last_command = [0.0, 0.0], [0.0]
    sim = [10.0]
    states = []
    last_state = [None]
    last_dwell = [None]
    dwell = []
    active = [False]
    collision = [None]
    commands = [0]
    trace = []
    ground_stops = []
    leg_paths = []
    diagnostics = {}
    command_trace = []
    command_epoch = None
    correction_times = [row[0] for row in fixture["map_odom"]] if args.recorded_tf else []
    encoder_pose = [0., 0., 0.]
    if correction_times:
        _, mx, my, mh = fixture["map_odom"][np.searchsorted(correction_times, 0., side="right")-1]
        dx, dy = plant.x-mx, plant.y-my
        encoder_pose = [dx*math.cos(mh)+dy*math.sin(mh), dy*math.cos(mh)-dx*math.sin(mh), plant.yaw-mh]

    def record_path(name, message):
        diagnostics[name] = [[p.pose.position.x, p.pose.position.y,
                              2*math.atan2(p.pose.orientation.z, p.pose.orientation.w)]
                             for p in message.poses]
        if name == "commanded_path" and active[0]:
            leg_paths.append(dict(time=sim[0], state=last_state[0], path=diagnostics[name]))

    def record_costmap(message):
        diagnostics["costmap"] = {
            "resolution": message.info.resolution, "width": message.info.width,
            "height": message.info.height,
            "origin": [message.info.origin.position.x, message.info.origin.position.y],
            "data": list(message.data),
        }

    node.create_subscription(NavPath, "/plan", lambda m: record_path("plan", m), 10)
    node.create_subscription(NavPath, "/pharmacy/commanded_path",
                             lambda m: record_path("commanded_path", m), 10)
    node.create_subscription(NavPath, "/lookahead_collision_arc",
                             lambda m: record_path("collision_arc", m), 10)
    node.create_subscription(OccupancyGrid, "/local_costmap/costmap", record_costmap, 10)

    def cmd(message):
        nonlocal command_epoch
        velocity[:] = [message.linear.x, message.angular.z]
        last_command[0] = sim[0]
        commands[0] += 1
        if (fixture or args.a_to_b_start is not None) and active[0]:
            command_trace.append([sim[0], *velocity])
            if command_epoch is None and max(map(abs, velocity)) > .001:
                command_epoch = sim[0]

    node.create_subscription(Twist, "/pharmacy/preview/cmd_vel", cmd, 10)

    def on_state(message):
        data = json.loads(message.data)
        if data != last_state[0]:
            if (args.mode in ("mission", "lab_return") and last_state[0] and
                    data["position"] != last_state[0]["position"] and active[0]
                    and not (args.mode == "lab_return" and not ground_stops and data["state"] == "QR2")):
                name = data["position"]
                x, y, yaw = points[name]
                arm = vehicle["body_center_ahead_of_axle"]
                dx, dy = vehicle.get("c_goal_offset", [0., 0.]) if name == "C" else (0., 0.)
                error = math.hypot(plant.x + arm*math.cos(plant.yaw) - x - arm*math.cos(yaw) - dx,
                                   plant.y + arm*math.sin(plant.yaw) - y - arm*math.sin(yaw) - dy)
                ground_stops.append(dict(station=name, time=sim[0], window_error_m=error,
                                         pose=[plant.x, plant.y, plant.yaw]))
            states.append({"t": round(sim[0], 3), **data})
            last_state[0] = data
        if data["state"] != last_dwell[0]:
            if last_dwell[0] in ("QR1", "QR2") and dwell:
                dwell[-1]["seconds"] = round(sim[0]-dwell[-1]["start"], 3)
            if data["state"] in ("QR1", "QR2"):
                dwell.append({"stage": data["state"], "start": sim[0]})
            last_dwell[0] = data["state"]
        if data["state"] == "QR1":
            qr.publish(String(data=json.dumps({"samples": args.samples, "lab": args.lab, "valid": True})))
        elif data["state"] == "QR2":
            ocr.publish(String(data='{"wait_seconds":0}'))

    node.create_subscription(String, "/pharmacy/state", on_state, 10)
    if fixture:
        lidar = fixture
    elif args.mode in ("mission", "lab_return"):
        profile = project / "config/r3plus_simulation.json"
        lidar = json.loads(profile.read_text(encoding="utf8"))["lidar"]
    else:
        lidar = dict(laser_count=180, angle_min=-math.pi, angle_increment=2*math.pi/180,
                     range_min=.03, range_max=3.5)
    laser_count = lidar["laser_count"]
    angle_min, angle_step = lidar["angle_min"], lidar["angle_increment"]
    laser_angles = angle_min + np.arange(laser_count)*angle_step
    range_min, range_max = lidar["range_min"], lidar["range_max"]
    report["laser_count"] = laser_count
    ray_limit = min(range_max, math.hypot(*occupied.shape)*resolution)
    distances = np.arange(.04, ray_limit+.01, resolution)

    def publish(dt, scan=False):
        sim[0] += dt
        if active[0]:
            previous_speed = plant.speed
            linear, angular = velocity if sim[0]-last_command[0] < .3 else (0, 0)
            plant.step(linear, angular, dt/2)
            plant.step(linear, angular, dt/2)
            if fixture or args.amcl or modeled_pose:
                mid = encoder_pose[2] + .5*plant.omega*dt
                encoder_pose[0] += odom_scale*plant.encoder_speed*math.cos(mid)*dt
                encoder_pose[1] += odom_scale*plant.encoder_speed*math.sin(mid)*dt
                encoder_pose[2] += plant.omega*dt
            c, s = math.cos(plant.yaw), math.sin(plant.yaw)
            world = body @ np.array([[c, s], [-s, c]]) + [plant.x, plant.y]
            if np.any(blocked(world[:, 0], world[:, 1])) and collision[0] is None:
                collision[0] = {"t": sim[0], "pose": [plant.x, plant.y, plant.yaw]}
            report["max_speed"] = max(report["max_speed"], plant.speed)
            report["max_angular_speed"] = max(report["max_angular_speed"], abs(plant.omega))
            report["max_acceleration"] = max(report["max_acceleration"], abs(plant.speed-previous_speed)/dt)
            report["max_curvature"] = max(report["max_curvature"], abs(plant.curvature))
        stamp = Clock()
        stamp.clock.sec = int(sim[0])
        stamp.clock.nanosec = int((sim[0] % 1)*1e9)
        clock.publish(stamp)
        root, base = TransformStamped(), TransformStamped()
        for message, parent, child in ((root, "map", "odom"), (base, "odom", "base_link")):
            message.header.stamp = stamp.clock
            message.header.frame_id, message.child_frame_id = parent, child
            message.transform.rotation.w = 1.0
        bx, by, bh = plant.x, plant.y, plant.yaw
        if fixture or args.amcl or modeled_pose:
            bx, by, bh = encoder_pose
        if modeled_pose:
            # The localized frame can start biased relative to the laser-registered
            # map frame. Use synthetic relative displacement, never live-run TF.
            dx,dy = plant.x-ground_start[0],plant.y-ground_start[1]
            fix = (initial_estimate[0]+sensor_c*dx-sensor_s*dy,
                   initial_estimate[1]+sensor_s*dx+sensor_c*dy)
            mx, my, heading = sensor.update(encoder_pose, fix, dt, scan)
            correction_yaw = heading-bh
            c, s = math.cos(correction_yaw), math.sin(correction_yaw)
            root.transform.translation.x = mx-c*bx+s*by
            root.transform.translation.y = my-s*bx-c*by
            root.transform.rotation.z = math.sin(correction_yaw/2)
            root.transform.rotation.w = math.cos(correction_yaw/2)
            root_time = sim[0]+sensor.tf_lead
            root.header.stamp = type(stamp.clock)(sec=int(root_time), nanosec=int((root_time%1)*1e9))
        if correction_times:
            elapsed = sim[0]-command_epoch if command_epoch is not None else 0.
            idx = np.searchsorted(correction_times, elapsed, side="right")-1
            _, mx, my, mh = fixture["map_odom"][idx]
            root.transform.translation.x, root.transform.translation.y = mx, my
            root.transform.rotation.z, root.transform.rotation.w = math.sin(mh/2), math.cos(mh/2)
        base.transform.translation.x, base.transform.translation.y = bx, by
        base.transform.rotation.z, base.transform.rotation.w = math.sin(bh/2), math.cos(bh/2)
        tf.sendTransform([base] if args.amcl else [root, base])
        message = Odometry()
        message.header, message.child_frame_id = base.header, "base_link"
        message.pose.pose.position.x, message.pose.pose.position.y = bx, by
        message.pose.pose.orientation = base.transform.rotation
        message.twist.twist.linear.x, message.twist.twist.angular.z = odom_scale*plant.encoder_speed, plant.omega
        odom.publish(message)
        if scan:
            lx, ly = vehicle["laser_pose"][:2]
            c, s = math.cos(plant.yaw), math.sin(plant.yaw)
            x, y = plant.x+c*lx-s*ly, plant.y+s*lx+c*ly
            angles = laser_angles+plant.yaw+vehicle["laser_pose"][-1]
            hits = blocked(x+np.cos(angles[:, None])*distances,
                           y+np.sin(angles[:, None])*distances, laser=True)
            ranges = np.where(hits.any(axis=1), distances[np.argmax(hits, axis=1)], float("inf"))
            message = LaserScan()
            message.header.stamp, message.header.frame_id = stamp.clock, "laser"
            message.angle_min, message.angle_increment = angle_min, angle_step
            message.angle_max = message.angle_min+(laser_count-1)*message.angle_increment
            ranges[(ranges < range_min) | (ranges > range_max)] = float("inf")
            message.range_min, message.range_max = range_min, range_max
            message.ranges = ranges.astype(float).tolist()
            scans.publish(message)
            if active[0]:
                trace.append([round(sim[0], 3), plant.x, plant.y, plant.yaw, plant.speed, plant.omega])

    step_count = [0]
    def advance(seconds):
        end = sim[0]+seconds
        while sim[0] < end:
            before = time.monotonic()
            publish(.02, scan=step_count[0] % 5 == 0)
            step_count[0] += 1
            while time.monotonic()-before < .02/args.speedup:
                rclpy.spin_once(node, timeout_sec=.001)

    def await_future(future, seconds=15):
        end = sim[0]+seconds
        while not future.done() and sim[0] < end:
            advance(.02)
        if not future.done():
            raise TimeoutError("ROS request timed out")
        return future.result()

    def launch(command):
        processes.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                          start_new_session=True))

    action = ActionClient(node, NavigateThroughPoses, "/navigate_through_poses")
    try:
        launch(["ros2", "launch", str(project/"launch/navigation.launch.py"),
                "preview:=true", "localization:="+str(args.amcl).lower(), "use_sim_time:=true",
                "vehicle_file:="+str(project/"config/vehicle.yaml"),
                "map:="+str(project/"maps/competition.yaml")])
        ready_nodes = ["map_server", *(["amcl"] if args.amcl else []), "planner_server", "controller_server", "bt_navigator"]
        if vehicle["model"] != "ackermann":
            ready_nodes.append("velocity_smoother")
        for name in ready_nodes:
            service = node.create_client(GetState, "/" + name + "/get_state")
            end = sim[0]+180
            ready = False
            while sim[0] < end:
                advance(.1)
                if processes[0].poll() is not None:
                    raise RuntimeError("Nav2 launch exited")
                if service.service_is_ready():
                    if await_future(service.call_async(GetState.Request())).current_state.id == 3:
                        ready = True
                        break
            node.destroy_client(service)
            if not ready:
                raise RuntimeError(name+" did not activate")
            if name == "amcl":
                seed = PoseWithCovarianceStamped()
                seed.header.frame_id = "map"
                seed.header.stamp.sec = int(sim[0])
                seed.header.stamp.nanosec = int(sim[0]%1*1e9)
                seed.pose.pose.position.x, seed.pose.pose.position.y = initial_estimate[:2]
                seed.pose.pose.orientation.z = math.sin(initial_estimate[2]/2)
                seed.pose.pose.orientation.w = math.cos(initial_estimate[2]/2)
                for idx in (0, 7, 35):
                    seed.pose.covariance[idx] = .0025
                seed_pub.publish(seed)
        advance(2)
        report["lifecycle"] = "active"
        # Read back the live plugin values rather than reporting only the input YAML.
        report["active_navigation_parameters"] = {}
        for server, expected in (
            ("planner_server", {"GridBased.minimum_turning_radius": vehicle["planning_turning_radius"]}),
            ("controller_server", {
                "FollowPath.vx_max": vehicle["max_speed"],
                "FollowPath.vx_min": -vehicle["max_reverse_speed"],
                "FollowPath.wz_max": vehicle["max_angular_speed"],
                "FollowPath.AckermannConstraints.min_turning_r": vehicle["planning_turning_radius"],
            } if vehicle.get("tracking_controller") == "mppi" else {
                "FollowPath.desired_linear_vel": vehicle["max_speed"],
                "FollowPath.min_lookahead_dist": vehicle["tracking_min_lookahead"],
                "FollowPath.max_lookahead_dist": vehicle["tracking_max_lookahead"],
                "FollowPath.lookahead_time": vehicle["tracking_lookahead_time"],
                "FollowPath.regulated_linear_scaling_min_radius": vehicle["regulated_turn_radius"],
                "FollowPath.approach_velocity_scaling_dist": vehicle["approach_velocity_scaling_dist"],
            }),
        ):
            client = node.create_client(GetParameters, f"/{server}/get_parameters")
            try:
                if not client.wait_for_service(timeout_sec=3):
                    raise RuntimeError(f"Parameter service unavailable: {server}")
                response = await_future(client.call_async(GetParameters.Request(names=list(expected))))
                actual = {key: field.double_value for key, field in zip(expected, response.values)}
                report["active_navigation_parameters"][server] = actual
                if actual != expected:
                    raise RuntimeError(f"Active {server} settings differ: {actual} vs {expected}")
            finally:
                node.destroy_client(client)
        if fixture:
            follower = ActionClient(node, FollowPath, "/follow_path")
            try:
                if not follower.wait_for_server(timeout_sec=5):
                    raise RuntimeError("FollowPath unavailable")
                path = NavPath()
                path.header.frame_id = fixture["frame"]
                path.header.stamp.sec = int(sim[0])
                path.header.stamp.nanosec = int((sim[0] % 1)*1e9)
                for x, y, z, qx, qy, qz, qw in fixture["poses"]:
                    p = PoseStamped()
                    p.header = path.header
                    p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
                    q = p.pose.orientation
                    q.x, q.y, q.z, q.w = qx, qy, qz, qw
                    path.poses.append(p)
                record_path("commanded_path", path)
                active[0] = True
                report["tracking_profile"] = tracking_profile(path_values(path), vehicle)
                goal = await_future(follower.send_goal_async(FollowPath.Goal(
                    path=path, controller_id=report["tracking_profile"], goal_checker_id="general_goal_checker")))
                if not goal.accepted:
                    raise RuntimeError("Recorded path rejected")
                result = goal.get_result_async()
                deadline = sim[0] + args.timeout
                while not result.done() and sim[0] < deadline and not collision[0]:
                    advance(.02)
                if not result.done():
                    await_future(goal.cancel_goal_async())
                status = await_future(result).status
                if command_epoch is not None:
                    report["action_end_s"] = sim[0]-command_epoch
                    # Keep simulating the chassis after Nav2 stops: a result
                    # is not the instant at which a moving physical car stops.
                    velocity[:] = [0., 0.]
                    advance(2.)
                report.update(status=status, diagnostics=diagnostics, collision=collision[0],
                              command_trace=command_trace, passed=status == 4 and not collision[0])
            finally:
                follower.destroy()
        elif args.mode == "edges":
            pairs = [("START", "QR1")]
            pairs += [("QR1", p) for p in "ABC"] + [("C", "A"), ("C", "B"), ("A", "B")]
            pairs += [(p, "QR2") for p in "ABC"]
            pairs += [("QR2", "LAB%d" % n) for n in range(1, 5)]
            pairs += [("LAB%d" % n, "QR1") for n in range(1, 5)]
            if args.edge:
                selected = tuple(args.edge.split(":"))
                if selected not in pairs:
                    raise ValueError("Unknown directed connection: " + args.edge)
                pairs = [selected]
            for start, end in pairs:
                active[0] = False
                plant.reset(points[start])
                velocity[:] = [0, 0]
                collision[0] = None
                edge_trace_start = len(trace)
                advance(1)
                for name in ("local_costmap", "global_costmap"):
                    service = node.create_client(
                        ClearEntireCostmap, "/"+name+"/clear_entirely_"+name)
                    service.wait_for_service(timeout_sec=3)
                    await_future(service.call_async(ClearEntireCostmap.Request()))
                    node.destroy_client(service)
                advance(.5)
                active[0] = True
                before = sim[0]
                x, y, yaw = points[end]
                phases = []
                targets = []
                # Keep the isolated test identical to the real task node: the
                # tight C departure is a separate reverse-and-stop leg before
                # the forward navigation goal is sent.
                retreat = (departure_pose(start, end, points[start])
                           if start == "C" and end in ("A", "B") else None)
                if retreat is not None:
                    targets.append(("retreat", [retreat]))
                targets.append(("goal", list(approach_poses(
                    points[end], .05 if end == "B" else .18))))
                result = None
                status = None
                for phase_name, phase_points in targets:
                    poses = []
                    for px, py, angle in phase_points:
                        pose = PoseStamped()
                        pose.header.frame_id = "map"
                        pose.pose.position.x, pose.pose.position.y = px, py
                        pose.pose.orientation.z = math.sin(angle/2)
                        pose.pose.orientation.w = math.cos(angle/2)
                        poses.append(pose)
                    goal = await_future(action.send_goal_async(
                        NavigateThroughPoses.Goal(poses=poses)))
                    if not goal.accepted:
                        raise RuntimeError("Goal rejected: "+start+"->"+end+" ("+phase_name+")")
                    result = goal.get_result_async()
                    phase_start = sim[0]
                    while (not result.done() and sim[0]-before < args.timeout
                           and collision[0] is None):
                        advance(.02)
                    status = result.result().status if result.done() else None
                    phases.append({
                        "name": phase_name,
                        "status": status,
                        "seconds": round(sim[0]-phase_start, 3),
                        "retreat_pose": phase_points[0] if phase_name == "retreat" else None,
                    })
                    if status != 4 or collision[0] is not None:
                        break
                    if phase_name == "retreat":
                        # Match task_state_node.py: command zero, wait until
                        # odometry reports a settled vehicle before turning.
                        velocity[:] = [0, 0]
                        advance(.8)
                if result is not None and not result.done():
                    await_future(goal.cancel_goal_async())
                    await_future(result)
                entry = {"from": start, "to": end, "status": status, "seconds": round(sim[0]-before, 3),
                         "distance": plant.distance, "collision": collision[0],
                         "trace_range": [edge_trace_start, len(trace)],
                         "endpoint_error": math.hypot(plant.x-x, plant.y-y),
                         "yaw_error": abs(math.atan2(math.sin(plant.yaw-yaw), math.cos(plant.yaw-yaw))),
                         "phases": phases}
                if status != 4:
                    entry["diagnostics"] = dict(diagnostics)
                report["edges"].append(entry)
                print(json.dumps(entry), flush=True)
                if not result.done():
                    await_future(goal.cancel_goal_async())
                    await_future(result)
                active[0] = False
                advance(.5)
            report["passed"] = all(e["status"] == 4 and e["collision"] is None
                                   and e["endpoint_error"] <= .10 and e["yaw_error"] <= .45
                                   for e in report["edges"])
        else:
            task_command = (["/usr/bin/python3", str(project/"tools/sim_lab_return.py"), args.samples, str(args.lab)]
                            if args.mode == "lab_return" else ["ros2", "run", "pharmacy_ros2", "task_state_node"])
            if args.a_to_b_start is not None:
                task_command = ["/usr/bin/python3", str(Path(__file__).with_name("sim_lab_return.py")), "AB", "3", "--a-to-b"]
            launch([*task_command, "--ros-args",
                    "-p", "route_file:="+str(project/"config/route.yaml"),
                    "-p", "laps:="+str(vehicle.get("competition_laps", 3)),
                    "-p", "vehicle_file:="+str(project/"config/vehicle.yaml"),
                    "-p", "command_topic:=/pharmacy/preview/cmd_vel",
                    "-p", "use_sim_time:=true"])
            service = node.create_client(Trigger, "/pharmacy/start")
            end = sim[0]+30
            while not service.service_is_ready() and sim[0] < end:
                advance(.1)
            # Service discovery may complete before sensor subscriptions.
            # Let the task node receive the test scan/odometry before starting.
            ready_until = sim[0] + 8.
            while sim[0] < ready_until:
                advance(.1)
                if (last_state[0] is not None and scans.get_subscription_count()
                        and odom.get_subscription_count()):
                    advance(.5)
                    break
            else:
                raise RuntimeError("Task sensor subscriptions did not become ready")
            ready_until = sim[0] + 6.
            while True:
                before = sim[0]
                active[0] = True
                response = await_future(service.call_async(Trigger.Request()))
                if response.success or not args.amcl or sim[0] >= ready_until:
                    break
                if not response.message.startswith((
                        "No map -> base_link localization", "Map localization is stale",
                        "START to QR1 requires a clear planning map corridor",
                        "Waiting for planning map", "Straight approach requires fresh lidar and odometry")):
                    break
                active[0] = False
                advance(.5)
            if not response.success:
                raise RuntimeError(response.message)
            laps = vehicle.get("competition_laps", 3)
            watchdog = max(240, 240 * laps) if args.stability else 240
            while sim[0]-before < watchdog and collision[0] is None:
                advance(.02)
                if last_state[0] and last_state[0]["state"] in ("DONE", "ERROR"):
                    break
                if args.a_to_b_start is not None and any(s["station"] == "B" for s in ground_stops):
                    break
                if args.mode == "lab_return" and last_state[0] and last_state[0]["position"] in ("A", "B", "C"):
                    break
            elapsed = sim[0]-before
            report.update(seconds=elapsed, state=last_state[0], recognition=dwell,
                          collision=collision[0], distance=plant.distance,
                          states=states, ground_stops=ground_stops, lab=args.lab, samples=args.samples,
                          leg_paths=leg_paths, stability=args.stability, watchdog_seconds=watchdog)
            if not last_state[0] or last_state[0]["state"] != "DONE":
                report["diagnostics"] = dict(diagnostics)
            report["passed"] = bool(last_state[0] and last_state[0]["state"] == "DONE"
                                    and last_state[0]["laps"] == laps and (args.stability or elapsed <= 180)
                                    and collision[0] is None and len(dwell) == 2 * vehicle.get("competition_laps", 3)
                                    and all(4.9 <= d.get("seconds", 0) <= 5.3 for d in dwell))
            if args.a_to_b_start is not None:
                signs = []
                for _, linear, _ in command_trace:
                    if abs(linear) > .02:
                        sign = 1 if linear > 0 else -1
                        if not signs or signs[-1] != sign:
                            signs.append(sign)
                report["drive_directions"] = signs
                report["command_trace"] = command_trace
                report["passed"] = bool(collision[0] is None and signs == [-1, 1]
                                        and any(s["station"] == "B" for s in ground_stops))
            elif args.mode == "mission":
                pickups = [s for s in route.get("pickup_order", "CAB") if s in args.samples]
                expected = ["QR1"] + (pickups + ["QR2", f"LAB{args.lab}", "QR1"]) * laps
                report["station_order_ok"] = [s["station"] for s in ground_stops] == expected
                report["passed"] &= report["station_order_ok"]
                crossings = [s["time"] for s in ground_stops if s["station"] == "QR1"]
                lap_times = [b-a for a,b in zip(crossings, crossings[1:])]
                report["lap_times_seconds"] = lap_times
                if args.lap_limit is not None:
                    report["lap_limit_seconds"] = args.lap_limit
                    report["passed"] &= len(lap_times) == laps and all(0 < t <= args.lap_limit for t in lap_times)
            if args.mode == "lab_return":
                first_sample = next(p for p in "CAB" if p in args.samples)
                report["passed"] = bool(last_state[0] and last_state[0]["position"] == first_sample
                                        and last_state[0]["laps"] == 1 and not collision[0]
                                        and last_state[0]["state"] != "ERROR")
            report["passed"] &= bool(ground_stops) and all(
                stop["window_error_m"] <= vehicle["station_xy_tolerance"] for stop in ground_stops)
    except Exception as exc:
        report["error"] = str(exc)
        raise
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in reversed(processes):
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
        action.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
        log.close()
        report["commands"] = commands[0]
        target = output / ("dynamic_%s.json" % args.mode)
        target.write_text(json.dumps(report, indent=2))
        (output / ("dynamic_%s_trace.json" % args.mode)).write_text(json.dumps(trace))
        print("Report:", target, "passed:", report["passed"], flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
