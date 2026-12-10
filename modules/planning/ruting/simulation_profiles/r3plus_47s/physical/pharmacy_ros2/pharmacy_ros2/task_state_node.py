"""Coordinate perception, mission state, Nav2 goals, and vehicle motion commands."""

import ast
import json
import math
import os
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateThroughPoses, ComputePathThroughPoses, FollowPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .task_core import Mission, Task
from .straight_approach import StraightApproach, verify_station_pose
from .goal_approach import (
    collision_stop_is_arrival,
    departure_pose,
    mission_goal_poses,
    scan_footprint_clearance,
)
from .startup_centering import StartupCentering
from .station_plan import direction_sections, path_values, pickup_final_reverse, select_station_path, short_pickup_path, tracking_profile
from .leg_recovery import LegRecovery
from .qr2_approach import PATH as B_QR2_PATH


class LocalizationUnavailable(ValueError):
    pass


class TaskStateNode(Node):
    def __init__(self):
        super().__init__("pharmacy_task")
        for name, default in (
            ("route_file", ""), ("laps", 3), ("sample_goal", 0),
            ("qr1_timeout", 5.0),
            ("command_topic", "/cmd_vel"), ("vehicle_file", ""),
        ):
            self.declare_parameter(name, default)
        vehicle_path = self.get_parameter("vehicle_file").value
        vehicle = yaml.safe_load(Path(vehicle_path).read_text()) if vehicle_path else {}
        self.tracking_vehicle = vehicle
        self.footprint = ast.literal_eval(vehicle.get(
            "footprint", "[[0.1425,0.105],[0.1425,-0.105],[-0.1425,-0.105],[-0.1425,0.105]]"))
        self.laser_pose = vehicle.get("laser_pose", [0.0325, 0., 0.25, 0., 0., 0.])
        self.safe_stop_arrival_tolerance = float(
            vehicle.get("safe_stop_arrival_tolerance", .12))
        self.minimum_scan_clearance = float(vehicle.get("minimum_scan_clearance", .03))
        self.c_entry_yaw = float(vehicle.get("qr1_to_c_entry_yaw", .70))
        self.station_xy_tolerance = float(vehicle.get("station_xy_tolerance", .08))
        self.station_yaw_tolerance = float(vehicle.get("station_yaw_tolerance", .28))
        self.b_arrival_xy = float(vehicle.get("b_arrival_xy_tolerance", self.station_xy_tolerance))
        self.b_arrival_yaw = math.radians(float(vehicle.get(
            "b_arrival_yaw_deg", math.degrees(self.station_yaw_tolerance))))
        self.body_center_offset = float(vehicle.get("body_center_ahead_of_axle", 0.))
        self.c_goal_offset = tuple(vehicle.get("c_goal_offset", [-.022, -.048]))
        self.planned_maneuvers = (
            vehicle.get("model") == "ackermann"
            and vehicle.get("planner_allow_reversing", False) is True)
        self.machine = self.new_mission()
        self.clearance = None
        self.station_scan_map = self.station_scan = None
        self.lidar_frame = self.create_publisher(PoseStamped, "/pharmacy/lidar_map_from_odom", 2)
        self.localization_seed = self.create_publisher(PoseWithCovarianceStamped,"/initialpose",1)
        self.create_subscription(OccupancyGrid, "/map", self.receive_station_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, "/pharmacy/planning_map", self.receive_planning_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.points = {}
        self.goal = None
        self.pending = False
        self.departure_pose_wait = None
        self.pickup_continuation = None
        self.pickup_retreat_done = False
        self.pickup_final_endpoint = None
        self.cancel_future = None
        self.generation = 0
        self.last_state = ""
        self.interference_announced = False
        self.straight = None
        self.tf_hold_since = None
        self.straight_started = 0.
        self.straight_stopped = None
        self.station_wait = None
        self.section_endpoint = None
        self.dock_goal = None
        self.dock_started = None
        self.dock_moving = False
        self.brake_requested = False
        self.entry_distance = None
        self.signed_speed = 0.
        self.stop_response = vehicle.get("linear_response_delay", .275) + vehicle.get("linear_response_time_constant", .275)
        self.deceleration = vehicle.get("linear_deceleration", .9)
        self.sections = []
        self.cusp_wait = None
        self.leg_recovery = LegRecovery()
        self.retry_target = None
        self.still_since = None
        self.startup_centering = None
        self.departure_target = None
        self.departure_wait = None
        self.departure_still_since = None
        self.reverse_departure = None
        self.reverse_departure_started = None
        self.reverse_departure_start_pose = None
        self.braking_arrival_target = None
        self.braking_arrival_since = None
        self.braking_arrival_generation = None
        self.scan_received = 0.
        self.front_clearance = 0.
        self.scan_footprint_clearance = 0.
        self.odom_received = 0.
        self.measured_speed = 0.
        self.measured_yaw_rate = 0.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.straight_pub = self.create_publisher(
            Twist, self.get_parameter("command_topic").value, 10)
        self.approach_feedback = self.create_publisher(
            String, "/pharmacy/straight_tracking", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.publisher = self.create_publisher(String, "/pharmacy/state", 10)
        self.voice = self.create_publisher(String, "/pharmacy/say", 10)
        self.navigation = ActionClient(self, NavigateThroughPoses, "/navigate_through_poses")
        self.planner = ActionClient(self, ComputePathThroughPoses, "/compute_path_through_poses")
        self.follower = ActionClient(self, FollowPath, "/follow_path")
        self.commanded_path = self.create_publisher(NavPath, "/pharmacy/commanded_path", 10)
        self.create_subscription(String, "/pharmacy/qr_task", self.on_task, 10)
        self.create_subscription(String, "/pharmacy/lab_wait", self.on_wait, 10)
        self.create_service(Trigger, "/pharmacy/start", self.start)
        self.create_service(Trigger, "/pharmacy/stop", self.stop)
        self.create_timer(.05, self.tick)
        self.get_logger().info("Prepared; call /pharmacy/start explicitly to move")

    def new_mission(self):
        return Mission(laps=self.get_parameter("laps").value,
                       sample_goal=self.get_parameter("sample_goal").value,
                       qr1_timeout=float(self.get_parameter("qr1_timeout").value))

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def say(self, text):
        self.voice.publish(String(data=text))

    def load_points(self):
        # An uncalibrated route is allowed by the current operator-approved workflow;
        # preserve a warning so startup cannot be mistaken for route verification.
        path = Path(self.get_parameter("route_file").value).expanduser()
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(config, dict):
            raise ValueError("Invalid route configuration")
        if not config.get("calibrated", False):
            self.get_logger().warning(
                "Using the operator-approved reference route with calibrated=false")
        points = config["coordinates"]
        for name in ("START", "QR1", "QR2", "A", "B", "C", "LAB1", "LAB2", "LAB3", "LAB4"):
            values = points.get(name)
            if not isinstance(values, list) or len(values) != 3 or not all(
                type(v) in (int, float) and math.isfinite(v) for v in values
            ):
                raise ValueError("Missing or invalid [x,y,yaw]: " + name)
        return points

    def receive_planning_map(self, message):
        from .keepout import FootprintClearance
        self.clearance = FootprintClearance(message, self.footprint)

    def receive_station_map(self, message):
        from .keepout import StationScanMap
        self.station_scan_map = StationScanMap(message)

    def dock_pose(self):
        pose = self.map_pose(max_age=.25)
        if self.station_scan_map is None or self.station_scan is None:
            raise ValueError("Missing B docking scan or map")
        age = self.now_seconds() - Time.from_msg(self.station_scan.header.stamp).nanoseconds/1e9
        if not -.05 <= age <= .25:
            raise LocalizationUnavailable("B docking scan timestamp stale")
        return self.station_scan_map.locate(pose, self.station_scan, self.laser_pose)

    def start(self, request, response):
        del request
        if self.pending or self.goal is not None or (
            self.cancel_future is not None and not self.cancel_future.done()
        ) or self.machine.state in ("MOVING", "QR1", "QR2", "BUSY_WAIT"):
            response.message = "A mission or cancellation is active"
            return response
        try:
            self.points = self.load_points()
            if not self.navigation.wait_for_server(timeout_sec=20.0):
                raise ValueError("Nav2 /navigate_through_poses is not ready")
            self.machine = self.new_mission()
            vehicle_path = self.get_parameter("vehicle_file").value
            vehicle = (yaml.safe_load(Path(vehicle_path).read_text())
                       if vehicle_path else {})
            approach = StraightApproach(
                self.map_pose(), self.points["QR1"],
                max_speed=float(vehicle.get("initial_approach_speed", .18)),
                deceleration=float(vehicle.get("linear_deceleration", .9)),
                response_time=float(vehicle.get("initial_approach_response_time", .55)),
            )
            self.check_straight_sensors()
            if self.planned_maneuvers and (self.clearance is None or not math.isfinite(
                    self.clearance.penalty([self.map_pose(), self.points["QR1"]]))):
                raise ValueError("START to QR1 requires a clear planning map corridor")
            self.generation += 1
            self.machine.start()
            self.straight = approach
            self.startup_centering = StartupCentering()
            self.straight_pub.publish(Twist())
            self.straight_started = time.monotonic()
            self.straight_stopped = None
            self.get_logger().info(
                "START -> QR1: hold stopped/neutral for 2s before line tracking %.3fm; "
                "no steering-angle feedback available" % approach.distance)
            response.success = True
            response.message = "Started: START -> QR1"
        except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
            response.message = str(exc)
        return response

    def stop(self, request, response):
        del request
        self.generation += 1
        self.pickup_continuation = None
        self.pickup_retreat_done = False
        self.pickup_final_endpoint = None
        self.departure_target = self.departure_wait = None
        self.departure_pose_wait = None
        self.pending = False
        self.sections = []
        self.cusp_wait = None
        self.reverse_departure = None
        self.reverse_departure_started = None
        self.reverse_departure_start_pose = None
        self.braking_arrival_target = None
        self.braking_arrival_since = None
        self.braking_arrival_generation = None
        self.station_wait = None
        self.retry_target = None
        self.dock_goal = self.dock_started = None
        self.dock_moving = False
        self.leg_recovery = LegRecovery()
        self.end_straight()
        self.machine.stop()
        if self.goal is not None:
            self.cancel_future = self.goal.cancel_goal_async()
            self.goal = None
        response.success, response.message = True, "Navigation cancellation requested"
        return response

    def on_scan(self, scan):
        self.station_scan = scan
        # START -> QR1 uses AMCL and odometry directly. Pace only needs the
        # scan-matched anchor once it is following a planned section.
        if (self.straight is None and self.station_scan_map is not None
                and self.lidar_frame.get_subscription_count()):
            stamp = Time.from_msg(scan.header.stamp)
            try:
                local = self.tf_buffer.lookup_transform("odom","base_link",stamp).transform
                prior = self.tf_buffer.lookup_transform("map","base_link",stamp).transform
                angle = lambda t: 2*math.atan2(t.rotation.z,t.rotation.w)
                x,y,h = self.station_scan_map.locate((prior.translation.x,prior.translation.y,
                    angle(prior)),scan,self.laser_pose)
                yaw = math.remainder(h-angle(local),math.tau)
                c,s = math.cos(yaw),math.sin(yaw)
                frame = self.stamped_pose((x-c*local.translation.x+s*local.translation.y,
                                          y-s*local.translation.x-c*local.translation.y,yaw))
                frame.header.stamp=scan.header.stamp
                self.lidar_frame.publish(frame)
            except (ValueError, LookupError):
                pass
            except Exception as exc:
                self.get_logger().debug("Scan transform unavailable: %s" % exc)
        front = [value for index, value in enumerate(scan.ranges)
                 if abs(math.atan2(math.sin(scan.angle_min+index*scan.angle_increment),
                                   math.cos(scan.angle_min+index*scan.angle_increment))) < .35
                 and math.isfinite(value) and scan.range_min < value < scan.range_max]
        self.front_clearance = min(front) if front else 0.
        self.scan_footprint_clearance = scan_footprint_clearance(
            scan, self.footprint, self.laser_pose)
        self.scan_received = time.monotonic()

    def on_odom(self, message):
        self.signed_speed = message.twist.twist.linear.x
        self.measured_speed = abs(self.signed_speed)
        self.measured_yaw_rate = message.twist.twist.angular.z
        now = time.monotonic()
        age = self.now_seconds() - Time.from_msg(message.header.stamp).nanoseconds / 1e9
        if not -.1 <= age <= .25:
            self.still_since = None
            self.odom_received = 0.
            return
        if self.measured_speed < .02 and abs(self.measured_yaw_rate) < .08:
            if self.still_since is None or now - self.odom_received > .25:
                self.still_since = now
        else:
            self.still_since = None
        self.odom_received = now

    def settled_after(self, start, duration):
        # 按最近一帧里程计的接收时刻计算停稳时长，防止消息断流后定时器把等待时间算成停稳时间。
        return (self.still_since is not None and time.monotonic() - self.odom_received <= .25
                and self.odom_received - max(self.still_since, start) >= duration)

    def map_pose(self, max_age=.75):
        try:
            transform = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except Exception as exc:
            raise LocalizationUnavailable("No map -> base_link localization") from exc
        age = (self.get_clock().now().nanoseconds
               - Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
        if not -.1 <= age < max_age:
            raise LocalizationUnavailable("Map localization is stale (TF age %.3fs)" % age)
        t = transform.transform
        q = t.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return t.translation.x, t.translation.y, yaw

    def check_station_pose(self, target, endpoint):
        try:
            laser_station = target in ("C", "A", "B", "QR2", "LAB3") or (target == "QR1" and self.machine.returning)
            actual = (self.dock_pose() if laser_station and
                      "b_station_yaw_deg" in getattr(self, "tracking_vehicle", {})
                      else self.map_pose(max_age=.25))
            xy_limit = self.b_arrival_xy if target == "B" else self.station_xy_tolerance
            yaw_limit = self.b_arrival_yaw if target == "B" else self.station_yaw_tolerance
            distance, heading = verify_station_pose(actual, endpoint, xy_limit, yaw_limit)
            if target in self.points:
                def center(pose):
                    x, y, yaw = pose
                    return x + self.body_center_offset * math.cos(yaw), y + self.body_center_offset * math.sin(yaw)
                x, y = center(self.points[target])
                if target == "C":
                    x, y = x + self.c_goal_offset[0], y + self.c_goal_offset[1]
                window_error = math.dist(center(actual), (x, y))
                if window_error > xy_limit:
                    raise ValueError(f"window_error_cm={window_error * 100:.2f}")
        except LocalizationUnavailable:
            raise
        except ValueError as exc:
            raise ValueError("Station %s FAIL %s" % (target, exc)) from exc
        self.get_logger().info("Station %s PASS position_error_cm=%.2f yaw_error_deg=%.2f pose=%s endpoint=%s" %
                               (target, 100 * distance, math.degrees(heading), actual, endpoint))

    def begin_braking_arrival(self, target, distance):
        """Hand off a moving goal before Nav2's terminal controller overshoots.

        The hand-off is based on the measured map pose and measured odometry,
        not on the action result.  This keeps an Ackermann vehicle from
        continuing to steer after it has entered the physical stop zone.
        """
        if self.braking_arrival_target is not None:
            return
        self.braking_arrival_target = target
        self.braking_arrival_since = None
        self.braking_arrival_generation = self.generation
        self.generation += 1
        if self.goal is not None:
            self.cancel_future = self.goal.cancel_goal_async()
            self.goal = None
        self.pending = False
        self.straight_pub.publish(Twist())
        self.get_logger().info(
            "Braking hand-off for %s at %.3fm; measured speed %.3fm/s"
            % (target, distance, self.measured_speed))

    def tick_braking_arrival(self):
        target = self.braking_arrival_target
        if target is None:
            return False
        self.straight_pub.publish(Twist())
        now = time.monotonic()
        if now - self.odom_received > .75:
            self.braking_arrival_target = None
            self.braking_arrival_since = None
            self.braking_arrival_generation = None
            self.machine.fail("Odometry lost during arrival at " + target)
            return True
        if self.measured_speed >= .035:
            self.braking_arrival_since = None
            return True
        if self.braking_arrival_since is None:
            self.braking_arrival_since = now
            return True
        if now - self.braking_arrival_since < .35:
            return True
        try:
            x, y, _ = self.map_pose()
            tx, ty, _ = self.points[target]
            distance = math.hypot(float(tx) - x, float(ty) - y)
        except (ValueError, KeyError, TypeError):
            return True
        # This is a real-position hand-off.  Refuse to advance if braking
        # stopped outside the accepted point zone.
        if distance > .16:
            self.braking_arrival_target = None
            self.braking_arrival_since = None
            self.braking_arrival_generation = None
            self.machine.fail(
                "%s braking stop outside arrival zone: %.3fm" % (target, distance))
            return True
        self.get_logger().info(
            "Physical arrival confirmed at %s: distance %.3fm" % (target, distance))
        self.braking_arrival_target = None
        self.braking_arrival_since = None
        self.braking_arrival_generation = None
        self.departure_target = None
        self.interference_announced = False
        self.send(self.machine.arrive(target, self.now_seconds()))
        return True

    def check_braking_arrival(self):
        """Start braking early enough for the measured chassis response."""
        if self.planned_maneuvers:
            self.check_planned_stop()
            return
        target = self.machine.target
        if target != "C" or self.goal is None or self.braking_arrival_target is not None:
            return
        try:
            x, y, _ = self.map_pose()
            tx, ty, _ = self.points[target]
            distance = math.hypot(float(tx) - x, float(ty) - y)
        except (ValueError, KeyError, TypeError):
            return
        vehicle_path = self.get_parameter("vehicle_file").value
        try:
            vehicle = yaml.safe_load(Path(vehicle_path).read_text())
        except (OSError, TypeError, yaml.YAMLError):
            vehicle = {}
        response_time = float(vehicle.get("linear_response_time_constant", .25))
        deceleration = max(.1, float(vehicle.get("linear_deceleration", .9)))
        stop_margin = (
            self.measured_speed * response_time
            + self.measured_speed * self.measured_speed / (2. * deceleration)
            + .035
        )
        # Do not wait for the last 8 cm. At cruise speed that is physically
        # too late for this chassis; the dynamic margin is the minimum.
        trigger = max(.10, min(.32, stop_margin))
        if distance <= trigger:
            self.begin_braking_arrival(target, distance)

    def check_planned_stop(self):
        target = self.machine.target
        if (target and target != "B" and (target == "C" or self.single_pass_leg(target))
                and self.goal is not None and self.section_endpoint is not None
                and not self.sections and self.departure_target is None and self.dock_goal is None):
            if self.brake_requested:
                self.straight_pub.publish(Twist())
                return
            now = time.monotonic()
            if (now - self.odom_received > .25 or now - self.scan_received > .25
                    or not self.scan_footprint_clearance >= self.minimum_scan_clearance):
                return
            try:
                actual = self.map_pose(max_age=.25)
            except LocalizationUnavailable:
                return
            if target.startswith("LAB") and self.track_dynamic and self.settled_after(0., .12):
                try:
                    self.check_station_pose(target, self.section_endpoint)
                except ValueError:
                    pass
                else:
                    self.entry_distance = math.dist(actual[:2], self.section_endpoint[:2])
                    self.brake_requested = True
                    self.cancel_future = self.goal.cancel_goal_async()
                    self.straight_pub.publish(Twist())
                    return
            distance = math.dist(actual[:2], self.section_endpoint[:2])
            brake_early = False
            if target == "C":
                dx = self.section_endpoint[0] - actual[0]
                dy = self.section_endpoint[1] - actual[1]
                along = dx * math.cos(actual[2]) + dy * math.sin(actual[2])
                cross = dy * math.cos(actual[2]) - dx * math.sin(actual[2])
                speed = max(0., self.signed_speed)
                coast = speed * self.stop_response + speed**2 / (2 * self.deceleration)
                brake_early = (speed > .02 and abs(along - coast) <= .025
                               and abs(cross) <= self.station_xy_tolerance * .7)
            if (target.startswith("LAB") or target == "QR1" and self.machine.returning) and self.signed_speed > .04:
                coast = self.signed_speed * self.stop_response
                predicted = (actual[0] + coast * math.cos(actual[2]),
                             actual[1] + coast * math.sin(actual[2]))
                dx = self.section_endpoint[0] - predicted[0]
                dy = self.section_endpoint[1] - predicted[1]
                along = dx * math.cos(actual[2]) + dy * math.sin(actual[2])
                brake_early = (distance <= .25 and along <= .012 and
                               math.hypot(dx, dy) < self.station_xy_tolerance * .7)
            capture = .035 if target == "C" else self.station_xy_tolerance
            if distance <= capture or brake_early:
                self.entry_distance = distance
                self.brake_requested = True
                self.cancel_future = self.goal.cancel_goal_async()
                self.straight_pub.publish(Twist())
                self.get_logger().info(f"{target} entered at {distance:.3f}m; braking for next leg")
            return
        accept_stopped_pickup = (
            (self.machine.position, self.machine.target) == ("A", "B")
            and bool(self.tracking_vehicle.get("a_to_b_retreat_distances"))
            and self.dock_goal is None
        )
        if (self.goal is not None and self.section_endpoint is not None and not self.sections
                and not self.brake_requested and (getattr(self, "track_dynamic", False) or accept_stopped_pickup)
                and self.settled_after(0.,.08)):
            try:
                pose = self.dock_pose()
                target = self.machine.target
                x,y,h = self.points[target]
                ox,oy = self.c_goal_offset if target=="C" else (0.,0.)
                arm = self.body_center_offset
                window = math.hypot(pose[0]-x-ox+arm*(math.cos(pose[2])-math.cos(h)),
                                    pose[1]-y-oy+arm*(math.sin(pose[2])-math.sin(h)))
                position_limit = self.b_arrival_xy if target == "B" else .07
                window_limit = self.b_arrival_xy if target == "B" else .065
                yaw_limit = self.b_arrival_yaw if target == "B" else self.station_yaw_tolerance
                verify_station_pose(pose,self.section_endpoint,position_limit,yaw_limit)
                if window <= window_limit:
                    self.brake_requested=True
                    self.cancel_future=self.goal.cancel_goal_async()
                    self.straight_pub.publish(Twist())
                    return
            except (ValueError, KeyError):
                pass
        if (self.goal is None or self.section_endpoint is None or self.brake_requested
                or self.departure_target is not None
                or time.monotonic() - self.odom_received > .15
                or not .04 <= self.measured_speed <= .25):
            return
        try:
            x, y, yaw = self.map_pose(max_age=.2)
        except ValueError:
            return
        tx, ty, heading = self.section_endpoint
        dt = self.stop_response + self.measured_speed / (2 * self.deceleration)
        turn = self.measured_yaw_rate * dt
        dx = self.signed_speed * dt * math.cos(yaw + turn / 2)
        dy = self.signed_speed * dt * math.sin(yaw + turn / 2)
        station = self.machine.target
        if self.dock_goal is not None and not self.sections:
            gx, gy, target_yaw, sign = self.dock_goal
            cs, sn = math.cos(target_yaw), math.sin(target_yaw)
            along = sign*((gx-x)*cs + (gy-y)*sn)
            cross = -(x-gx)*sn + (y-gy)*cs
            if along <= .38 and sign*self.signed_speed > 0:
                # 不允许跟踪器越过中间点后再次换向。实际姿态由停稳后的雷达入位控制复查。
                self.brake_requested = True
                self.cancel_future = self.goal.cancel_goal_async()
                self.straight_pub.publish(Twist())
                self.get_logger().info(f"B straight entry handoff along={along:.3f} cross={cross:.3f}")
                return
        if ((tx-x)*dx + (ty-y)*dy <= 0 or math.hypot(tx-x-dx, ty-y-dy) > self.station_xy_tolerance * .55
                or abs(math.remainder(heading-yaw-turn, math.tau)) > self.station_yaw_tolerance * .90):
            return
        if not self.sections and self.dock_goal is None:
            # 横向误差不会随滑行消失。沿行驶方向则等预计停车点更接近目标再交接。
            travel = math.hypot(dx, dy)
            along = ((tx-x)*dx + (ty-y)*dy) / travel - travel
            if along > .18 * self.station_xy_tolerance:
                return
            sx, sy, sh = self.points[station]
            arm = self.body_center_offset
            ox, oy = self.c_goal_offset if station == "C" else (0., 0.)
            window_dx = x + dx - sx - ox + arm * (math.cos(yaw + turn) - math.cos(sh))
            window_dy = y + dy - sy - oy + arm * (math.sin(yaw + turn) - math.sin(sh))
            if math.hypot(window_dx, window_dy) > .65 * self.station_xy_tolerance:
                return
        self.brake_requested = True
        self.cancel_future = self.goal.cancel_goal_async()
        self.straight_pub.publish(Twist())
        self.get_logger().info("Predicted section stop, waiting for FollowPath to release control")

    def check_straight_sensors(self):
        now = time.monotonic()
        if now-self.scan_received > .75 or now-self.odom_received > .75:
            raise ValueError("Straight approach requires fresh lidar and odometry")
        if self.front_clearance < .22:
            raise ValueError("Straight approach front clearance below 0.22m")

    def end_straight(self):
        self.tf_hold_since = None
        if self.straight is not None:
            self.straight_pub.publish(Twist())
            self.straight = None
        self.startup_centering = None

    def begin_reverse_departure(self, target):
        """Back straight out of C before asking Nav2 for the forward leg."""
        # This is a task-layer reverse command, separate from Nav2's Reeds-Shepp path.
        pose = self.map_pose()
        self.reverse_departure = target
        self.reverse_departure_started = time.monotonic()
        self.reverse_departure_start_pose = pose
        self.departure_target = target
        self.departure_still_since = None
        self.get_logger().info(
            "C departure: direct reverse %.2fm before %s" % (.30, target))

    def tick_reverse_departure(self):
        target = self.reverse_departure
        if target is None:
            return False
        now = time.monotonic()
        if now - self.reverse_departure_started > 8.0:
            self.straight_pub.publish(Twist())
            self.reverse_departure = None
            self.reverse_departure_start_pose = None
            self.departure_target = None
            self.machine.fail("C reverse departure timed out before " + target)
            return True
        try:
            x, y, _ = self.map_pose()
        except ValueError:
            self.straight_pub.publish(Twist())
            return True
        sx, sy, syaw = self.reverse_departure_start_pose
        backward = -(x - sx) * math.cos(syaw) - (y - sy) * math.sin(syaw)
        lateral = abs(-(x - sx) * math.sin(syaw) + (y - sy) * math.cos(syaw))
        if backward < .30 and lateral < .10:
            command = Twist()
            command.linear.x = -.10
            self.straight_pub.publish(command)
            return True
        self.straight_pub.publish(Twist())
        if self.measured_speed < .025:
            if self.departure_still_since is None:
                self.departure_still_since = now
            elif now - self.departure_still_since >= .45:
                self.reverse_departure = None
                self.reverse_departure_start_pose = None
                self.reverse_departure_started = None
                self.departure_wait = (target, now)
                self.departure_still_since = None
                self.get_logger().info("C reverse departure complete; preparing " + target)
        else:
            self.departure_still_since = None
        return True

    def tick_straight(self):
        try:
            if time.monotonic()-self.straight_started > 20.:
                raise ValueError("START -> QR1 straight approach timed out")
            self.check_straight_sensors()
            if self.startup_centering is not None:
                self.straight_pub.publish(Twist())
                if self.startup_centering.update(time.monotonic(), self.measured_speed):
                    self.startup_centering = None
                    self.straight_started = time.monotonic()
                    self.get_logger().info(
                        "Startup neutral hold complete; starting straight approach "
                        "(steering position unverified)")
                return
            now = time.monotonic()
            if self.tf_hold_since is not None and now - self.tf_hold_since >= 1.5:
                raise ValueError("START -> QR1: fresh localization and standstill unavailable after 1.5s")
            try:
                pose = self.map_pose(max_age=.25 if self.tf_hold_since is not None else .75)
            except ValueError as exc:
                self.straight_pub.publish(Twist())
                if self.tf_hold_since is None:
                    self.tf_hold_since = now
                    self.get_logger().warn(f"START -> QR1: holding zero velocity: {exc}")
                return
            if self.tf_hold_since is not None:
                if not self.settled_after(self.tf_hold_since, .15):
                    self.straight_pub.publish(Twist())
                    return
                self.tf_hold_since = None
            speed, angular = self.straight.command(pose, time.monotonic(), self.measured_yaw_rate,
                                                   self.measured_speed)
            command = Twist()
            command.linear.x = speed
            command.angular.z = angular
            self.straight_pub.publish(command)
            self.approach_feedback.publish(
                String(data=json.dumps(self.straight.diagnostics)))
            if self.straight.stopping:
                if self.straight_stopped is None:
                    self.straight_stopped = time.monotonic()
                if self.settled_after(self.straight_stopped, .6):
                    self.check_station_pose("QR1", self.straight.target)
                    self.end_straight()
                    self.interference_announced = False
                    self.send(self.machine.arrive("QR1", self.now_seconds()))
        except ValueError as exc:
            self.end_straight()
            self.machine.fail(str(exc))

    def send(self, target, departure_done=False, retry=False, source_pose=None):
        if not target:
            return
        if retry and self.machine.position == "C" and target == "A":
            departure_done = departure_done or self.pickup_retreat_done
        if not retry:
            self.pickup_retreat_done = departure_done and self.machine.position == "C" and target == "A"
            self.pickup_final_endpoint = None
        if not retry:
            self.leg_recovery = LegRecovery()
        if self.pending or self.goal is not None:
            self.machine.fail("Overlapping navigation goal")
            return
        poses = []
        distance = .18
        if (not self.planned_maneuvers and not departure_done
                and self.machine.position == "C"
                and target in ("A", "B")):
            self.begin_reverse_departure(target)
            return
        try:
            if source_pose is None:
                source_pose = self.departure_localization()
        except LocalizationUnavailable as exc:
            self.wait_for_departure_pose(
                target, exc, lambda pose: self.send(target, departure_done, retry, pose))
            return
        except ValueError:
            if self.planned_maneuvers:
                self.machine.fail("Fresh map pose required before planning " + target)
                return
            source_pose = self.points.get(self.machine.position)
        if source_pose is None:
            self.machine.fail("Cannot build goal without a localized source pose")
            return
        vehicle_path = self.get_parameter("vehicle_file").value
        vehicle = yaml.safe_load(Path(vehicle_path).read_text()) if vehicle_path else {}
        waypoints = mission_goal_poses(
            source_pose, self.points[target], self.machine.position, target,
            vehicle, distance=distance)
        self.departure_target = None
        for x, y, yaw in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            poses.append(pose)
        self.pending = True
        generation = self.generation
        self.get_logger().info(
            "Going to %s via %s (shared goal poses: %s)" %
            (target, self.machine.position,
             json.dumps(waypoints, separators=(",", ":"))))
        if self.planned_maneuvers:
            self.executor.create_task(self.plan_and_follow, source_pose, target, vehicle, generation,
                                      departure_done)
            return
        self.navigation.send_goal_async(NavigateThroughPoses.Goal(poses=poses)).add_done_callback(
            lambda future: self.accepted(future, target, generation))

    def stamped_pose(self, pose):
        x, y, yaw = pose
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def departure_localization(self):
        if self.tracking_vehicle.get("trajectory_reference") and self.measured_speed < .025:
            return self.dock_pose()
        return self.map_pose()

    def single_pass_leg(self, target):
        return target in ("B", "QR2") or target.startswith("LAB") or (
            target == "QR1" and self.machine.returning)

    async def compute_leg(self, source, goals):
        request = ComputePathThroughPoses.Goal()
        request.use_start, request.planner_id = True, "GridBased"
        request.start = self.stamped_pose(source)
        request.goals = [self.stamped_pose(goal) for goal in goals]
        handle = await self.planner.send_goal_async(request)
        if handle.accepted:
            result = await handle.get_result_async()
            if result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
                path = result.result.path
                if self.clearance is not None and math.isfinite(self.clearance.penalty(path_values(path))):
                    return path
        return None

    async def plan_and_follow(self, source, target, vehicle, generation, departure_done=False):
        try:
            if not self.planner.server_is_ready() or not self.follower.server_is_ready():
                raise ValueError("Nav2 planner/controller unavailable")
            origin = self.machine.position
            successor = (self.machine.remaining or ["QR2"])[0]
            vehicle = dict(vehicle, station_after_successor=next(iter(self.machine.remaining[1:]), "QR2"),
                           _footprint_clearance=self.clearance)
            canceled = lambda: generation != self.generation
            best = None
            curve_file = Path(self.get_parameter("vehicle_file").value).with_name(vehicle["trajectory_reference"])
            previous = "QR1"
            directed_pickup = vehicle.get("b_straight_entry_length") and (origin, target) in (
                ("C", "A"), ("C", "B"), ("A", "B"))
            require_pickup_planning = vehicle.get("a_to_b_retreat_distances") and (
                (origin, target, successor) in (("A", "B", "QR2"), ("C", "A", "B")))
            pickup = not directed_pickup and require_pickup_planning and origin == "C"
            continuation = self.pickup_continuation if pickup and departure_done else None
            self.pickup_continuation = None
            if continuation is not None:
                values = path_values(continuation)
                head = values[0]
                if (math.dist(source[:2], head[:2]) <= .015
                        and abs(math.remainder(source[2]-head[2], math.tau)) <= math.radians(3)
                        and self.clearance and math.isfinite(self.clearance.penalty([source, *values]))):
                    best = sum(math.dist(a[:2], b[:2]) for a,b in zip(values, values[1:])), continuation
            if pickup and departure_done and best is None:
                if self.pickup_final_endpoint is not None:
                    best = await pickup_final_reverse(self.compute_leg, source, self.pickup_final_endpoint,
                                                      self.points, vehicle, canceled)
                    if best is None:
                        raise ValueError("A staging stop: no clear reverse entry to A")
                else:
                    best = await short_pickup_path(self.compute_leg, source, successor, self.points,
                                                   vehicle, canceled, after_retreat=True)
                if best is None:
                    raise ValueError("C retreat complete: no clear continuation to A")
            for leg in json.loads(curve_file.read_text()):
                values = leg["path"]
                matching_leg = origin == previous and target == leg["station"]
                previous = leg["station"]
                if not matching_leg or directed_pickup or require_pickup_planning:
                    continue
                qr2_exit = (origin, target) == ("B", "QR2")
                if qr2_exit:
                    if math.dist(B_QR2_PATH[-1][:2], self.points[target][:2]) > self.station_xy_tolerance:
                        continue
                    values = B_QR2_PATH
                position_gap = math.dist(source[:2], values[0][:2])
                yaw_gap = abs(math.remainder(source[2]-values[0][2], math.tau))
                if origin == "C" or self.single_pass_leg(target):
                    lead = vehicle.get("tracking_min_lookahead", .36)
                    if position_gap + lead * abs(math.sin(yaw_gap)) > self.station_xy_tolerance:
                        continue
                    # 同时检查实测起点和按当前偏航进入首段时的车身包络。
                    angle = math.remainder(source[2]-values[0][2], math.tau)
                    cs, sn = math.cos(angle), math.sin(angle)
                    entry = [source]
                    travelled = 0.
                    for a, b in zip(values, values[1:]):
                        travelled += math.dist(a[:2], b[:2])
                        dx, dy = b[0]-values[0][0], b[1]-values[0][1]
                        entry.append((source[0]+cs*dx-sn*dy, source[1]+sn*dx+cs*dy, b[2]+angle))
                        if travelled >= lead:
                            break
                    if not self.clearance or not math.isfinite(self.clearance.penalty(entry)):
                        continue
                if (position_gap <= .13 and yaw_gap <= .28 and
                        time.monotonic()-self.scan_received < .3 and
                        self.scan_footprint_clearance >= self.minimum_scan_clearance and
                        self.clearance and math.isfinite(self.clearance.penalty(values))):
                    path = NavPath()
                    path.poses = [self.stamped_pose(pose) for pose in values]
                    path.header = path.poses[0].header
                    best = (sum(math.dist(a[:2], b[:2]) for a,b in zip(values, values[1:])), path)
                    self.tracking_profile_path = None if qr2_exit else path
                    self.get_logger().info(f"Using screened curve {origin} -> {target}")
                    break
            if best is None:
                best = await select_station_path(self.compute_leg, source, origin, target, successor,
                                                 self.points, vehicle, canceled)
            retreat = (departure_pose(origin, target, source)
                       if best is None and not directed_pickup and not departure_done and not self.single_pass_leg(target) else None)
            if retreat is not None:
                path = await self.compute_leg(source, [retreat])
                if generation != self.generation:
                    return
                if path is not None:
                    values = [p.pose.position for p in path.poses]
                    length = sum(math.hypot(b.x-a.x, b.y-a.y) for a, b in zip(values, values[1:]))
                    if length < .38 and all((b.x-a.x)*math.cos(source[2]) +
                                            (b.y-a.y)*math.sin(source[2]) <= .002
                                            for a, b in zip(values, values[1:])):
                        last = path.poses[-1].pose
                        pose = (last.position.x, last.position.y,
                                2 * math.atan2(last.orientation.z, last.orientation.w))
                        if pickup:
                            onward = await short_pickup_path(self.compute_leg, pose, successor, self.points,
                                                             vehicle, canceled, after_retreat=True)
                        else:
                            onward = await select_station_path(self.compute_leg, pose, origin, target,
                                                               successor, self.points, vehicle, canceled)
                        if onward is not None and not canceled():
                            best = length, path
                            self.departure_target = target
                            if pickup:
                                self.pickup_continuation = onward[1]
            if generation != self.generation:
                return
            if best is None:
                raise ValueError("No feasible station approach/departure for " + target)
            path = best[1]
            self.track_dynamic = path is getattr(self, "tracking_profile_path", None)
            def dispatch(now):
                if math.dist(now[:2], source[:2]) > .08 or abs(
                        math.remainder(now[2]-source[2], 2*math.pi)) > .20:
                    raise ValueError("Vehicle pose changed while computing station path")
                if pickup and departure_done and (time.monotonic()-self.scan_received > .3 or
                        not self.scan_footprint_clearance >= self.minimum_scan_clearance):
                    raise ValueError("C retreat complete: fresh clear scan required before forward motion")
                self.commanded_path.publish(path)
                self.sections = direction_sections(path)
                self.get_logger().info(f"Selected {origin} -> {target} sections={len(self.sections)} cost={best[0]:.3f}")
                self.follow_section(target, generation)

            try:
                now = self.departure_localization()
            except LocalizationUnavailable as exc:
                self.wait_for_departure_pose(target, exc, dispatch)
                return
            dispatch(now)
        except Exception as exc:
            if generation == self.generation:
                self.pending = False
                self.machine.fail(str(exc))

    def wait_for_departure_pose(self, target, reason, resume):
        self.straight_pub.publish(Twist())
        self.pending = True
        self.departure_pose_wait = (self.generation, time.monotonic(), target, resume)
        self.get_logger().warn(f"Holding before {target} for fresh localization: {reason}")

    def tick_departure_pose(self):
        generation, started, target, resume = self.departure_pose_wait
        self.straight_pub.publish(Twist())
        if generation != self.generation:
            self.departure_pose_wait = None
            self.pending = False
            return
        try:
            if time.monotonic() - started >= 1.5:
                raise ValueError(f"Fresh stationary localization unavailable before {target} for 1.5s")
            if not self.settled_after(started, .15):
                return
            try:
                pose = self.departure_localization()
            except LocalizationUnavailable:
                return
            self.departure_pose_wait = None
            self.pending = False
            resume(pose)
        except Exception as exc:
            self.departure_pose_wait = None
            self.pending = False
            self.machine.fail(str(exc))

    def follow_section(self, target, generation):
        self.brake_requested = False
        self.entry_distance = None
        path = self.sections.pop(0)
        controller = tracking_profile(path_values(path), self.tracking_vehicle)
        if (target in self.tracking_vehicle.get("station_chain_transit_targets", ())
                and self.tracking_vehicle.get("tracking_controller", "rpp") == "rpp"
                and self.tracking_vehicle.get("model") == "ackermann"
                and self.tracking_vehicle.get("steering_release_horizon", 0.) > 0):
            controller += "Transit"
        if target == "A" and not self.sections and controller.endswith("Transit"):
            controller = "PickupBend"
        origin = self.machine.position
        if self.tracking_vehicle.get("a_to_b_retreat_distances"):
            if (origin, target) == ("A", "B"):
                controller = "PickupBendTransit"
            elif (origin, target) == ("C", "A") and len(self.sections) == 1:
                self.pickup_retreat_done = True
                controller = "PickupSBendTransit"
        if self.track_dynamic:
            controller = "Pace"
        if ((self.machine.position == "B" and target == "QR2") or
                (target == "QR1" and self.machine.returning) or
                (target.startswith("LAB") and not self.track_dynamic)):
            controller = "PickupBend"
        if (target == "B" and not self.sections and "b_station_approach_speed" in self.tracking_vehicle
                and self.tracking_vehicle.get("tracking_controller", "rpp") == "rpp"):
            values = path_values(path)
            x, y, yaw = values[-1]
            index = next((i for i in reversed(range(len(values) - 1))
                          if math.dist(values[i][:2], (x, y)) >= .25), None)
            if index is not None and index > 0:
                dx, dy = x - values[index][0], y - values[index][1]
                sign = math.copysign(1., dx * math.cos(yaw) + dy * math.sin(yaw))
                self.dock_goal = (x, y, yaw, sign)
                path = NavPath(header=path.header, poses=path.poses[:index+1])
        self.get_logger().info(f"Following section to {target} with {controller}")
        request = FollowPath.Goal(path=path, controller_id=controller,
                                  goal_checker_id="pace_stop" if controller=="Pace" else "general_goal_checker")
        end = path.poses[-1].pose
        endpoint = (end.position.x, end.position.y, 2 * math.atan2(end.orientation.z, end.orientation.w))
        self.section_endpoint = endpoint
        self.pending = True
        self.follower.send_goal_async(request).add_done_callback(
            lambda future: self.accepted(future, target, generation, endpoint))

    def accepted(self, future, target, generation, endpoint=None):
        self.pending = False
        try:
            handle = future.result()
            if generation != self.generation:
                if handle.accepted:
                    self.cancel_future = handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.machine.fail("Nav2 rejected " + target)
                return
            self.goal = handle
            handle.get_result_async().add_done_callback(
                lambda result: self.arrived(result, target, generation, endpoint))
        except Exception as exc:
            if generation == self.generation:
                self.machine.fail("Navigation request: " + str(exc))

    def arrived(self, future, target, generation, endpoint=None):
        if generation != self.generation:
            return
        self.goal = None
        try:
            status = future.result().status
            handoff = self.brake_requested and status == GoalStatus.STATUS_CANCELED
            self.brake_requested = False
            self.section_endpoint = None
            if status != GoalStatus.STATUS_SUCCEEDED and not handoff:
                safe_stop = False
                try:
                    position = self.map_pose()
                    now = time.monotonic()
                    safe_stop = (not self.planned_maneuvers and status == GoalStatus.STATUS_ABORTED and
                        collision_stop_is_arrival(
                        target, position, self.points[target], self.measured_speed,
                        now - self.scan_received, now - self.odom_received,
                        self.scan_footprint_clearance,
                        tolerance=self.safe_stop_arrival_tolerance,
                        minimum_clearance=self.minimum_scan_clearance))
                except (ValueError, KeyError, TypeError):
                    pass
                if safe_stop:
                    self.get_logger().warning(
                        "Nav2 stopped on collision prediction at %s; accepting stationary "
                        "arrival within %.2fm with %.3fm measured lidar clearance" %
                        (target, self.safe_stop_arrival_tolerance,
                         self.scan_footprint_clearance))
                else:
                    if (status == GoalStatus.STATUS_ABORTED and self.pickup_retreat_done
                            and target == "A" and len(self.sections) == 1 and endpoint is not None):
                        try:
                            actual = self.departure_localization()
                            if math.dist(actual[:2], endpoint[:2]) <= .16:
                                self.pickup_final_endpoint = path_values(self.sections[0])[-1]
                        except ValueError:
                            pass
                    self.sections.clear()
                    self.departure_target = None
                    if self.single_pass_leg(target) and status == GoalStatus.STATUS_ABORTED:
                        self.straight_pub.publish(Twist())
                        self.machine.fail(f"{self.machine.position} -> {target}: FollowPath aborted; stopped on the selected path")
                        return
                    if self.planned_maneuvers and status == GoalStatus.STATUS_ABORTED:
                        self.request_leg_retry(target)
                        return
                    self.machine.fail("Nav2 failed %s (status %d)" % (target, status))
                    return
            if self.sections:
                self.straight_pub.publish(Twist())
                self.cusp_wait = (target, generation, time.monotonic())
                return
            if self.departure_target is not None:
                self.departure_target = None
                self.departure_wait = (target, time.monotonic())
                self.departure_still_since = None
                self.straight_pub.publish(Twist())
                self.get_logger().info("Retreat complete; waiting for stop before " + target)
                return
            if self.planned_maneuvers:
                # 验收实际下发的站点终点，其中已经包含进站朝向和窗口偏移。
                if endpoint is None:
                    raise ValueError("Missing commanded endpoint for " + target)
                self.straight_pub.publish(Twist())
                if target == "B" and getattr(self, "dock_goal", None):
                    self.dock_started = time.monotonic()
                    self.get_logger().info("B staging reached; braking before straight docking")
                    return
                self.station_wait = (target, endpoint, time.monotonic())
                self.get_logger().info(
                    f"FollowPath success {target} pose={self.map_pose()} "
                    f"endpoint={endpoint} speed={self.measured_speed:.3f}")
                return
            self.complete_station(target)
        except Exception as exc:
            self.machine.fail("Navigation result: " + str(exc))

    def request_leg_retry(self, target):
        self.dock_goal = self.dock_started = None
        self.straight_pub.publish(Twist())
        self.leg_recovery.begin(time.monotonic())
        self.retry_target = target
        self.get_logger().warning("Waiting for stop before replanning to " + target)

    def complete_station(self, target):
        if target=="QR1" and self.tracking_vehicle.get("trajectory_reference"):
            try:
                x,y,h=self.dock_pose()
                prior=self.map_pose()
                if math.hypot(x-prior[0],y-prior[1])>.025 or abs(math.remainder(h-prior[2],math.tau))>.04:
                    fixed=self.stamped_pose((x,y,h))
                    seed=PoseWithCovarianceStamped(header=fixed.header)
                    seed.pose.pose=fixed.pose
                    seed.pose.covariance[0]=seed.pose.covariance[7]=.025**2
                    seed.pose.covariance[35]=.045**2
                    self.localization_seed.publish(seed)
            except ValueError:
                pass
        if target in ("A", "B", "C"):
            self.say("取到%s窗口的样本" % target)
        elif target.startswith("LAB"):
            self.say("到达%s号化验窗口，样本数为%d" % (target[3:], len(self.machine.task.samples)))
        elif target == "QR1":
            self.interference_announced = False
        self.send(self.machine.arrive(target, self.now_seconds()))

    def on_task(self, message):
        if self.machine.state != "QR1":
            return
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict):
                return
            if (data.get("interference") or data.get("interference_samples")) and not self.interference_announced:
                self.say("识别到干扰样本，等待新任务")
                self.interference_announced = True
            if not data.get("valid", True):
                self.get_logger().warning("Unusable QR ignored: %s" % data.get("raw", ""))
                return
            if not data.get("lab"):
                self.get_logger().warning("Sample QR has no laboratory number: %s" % data)
                return
            task = Task.parse(data)
        except (ValueError, TypeError, KeyError):
            return
        if self.machine.task == task:
            return
        self.say("已识别%s窗口样本，送往%d号化验窗口" % (task.samples, task.lab))
        self.machine.accept_task(task)

    def on_wait(self, message):
        if self.machine.state != "QR2":
            return
        try:
            seconds = json.loads(message.data)["wait_seconds"]
            if type(seconds) is not int or seconds not in (0, 5, 6, 7, 8, 9, 10):
                return
            self.say("化验区空闲" if not seconds else "化验区忙碌，等待%d秒" % seconds)
            self.send(self.machine.accept_wait(seconds, self.now_seconds()))
        except (ValueError, KeyError, TypeError):
            return

    def publish_state(self):
        snapshot = json.dumps(self.machine.snapshot(), ensure_ascii=False)
        self.publisher.publish(String(data=snapshot))
        if snapshot != self.last_state:
            self.get_logger().info(snapshot)
            self.last_state = snapshot

    def c_scan_hold_reason(self):
        age = time.monotonic() - self.scan_received
        clearance = self.scan_footprint_clearance
        if not self.scan_received or age > .25:
            reason = "scan stale" if self.scan_received else "no scan received"
        elif not math.isfinite(clearance) or clearance < self.minimum_scan_clearance:
            reason = "insufficient scan clearance"
        else:
            return None
        age_text = f"{age:.3f}s" if self.scan_received else "unknown"
        return (f"{reason}: scan_age={age_text} (max 0.250s), "
                f"clearance={clearance:.3f}m (min {self.minimum_scan_clearance:.3f}m)")

    def tick(self):
        if self.departure_pose_wait is not None:
            self.tick_departure_pose()
            self.publish_state()
            return
        if getattr(self, "dock_started", None) is not None:
            self.tick_dock()
            self.publish_state()
            return
        if self.cusp_wait:
            target, generation, started = self.cusp_wait
            self.straight_pub.publish(Twist())
            if self.settled_after(0., .12):
                self.cusp_wait = None
                self.follow_section(target, generation)
            elif time.monotonic() - started > 5.:
                self.sections.clear()
                self.cusp_wait = None
                self.machine.fail("Direction change did not settle before " + target)
            self.publish_state()
            return
        if self.retry_target is not None:
            self.straight_pub.publish(Twist())
            now = time.monotonic()
            try:
                if self.leg_recovery.stopped(now, self.still_since, self.odom_received):
                    if now - self.scan_received > .25:
                        raise ValueError(f"Lidar scan stale by {now - self.scan_received:.3f}s before replan")
                    if self.scan_footprint_clearance < self.minimum_scan_clearance:
                        raise ValueError(f"Replan clearance {self.scan_footprint_clearance:.3f}m below "
                                         f"{self.minimum_scan_clearance:.3f}m")
                    self.map_pose(max_age=.25)
                    target, self.retry_target = self.retry_target, None
                    self.send(target, retry=True)
            except ValueError as exc:
                self.retry_target = None
                self.machine.fail(str(exc))
            self.publish_state()
            return
        if self.station_wait is not None:
            target, endpoint, started = self.station_wait
            self.straight_pub.publish(Twist())
            try:
                if time.monotonic() - started > 5.:
                    if target == "C" and self.settled_after(0., .12):
                        reason = self.c_scan_hold_reason()
                        if reason:
                            raise ValueError(f"C departure held for 5s; {reason}")
                    raise ValueError("Station %s FAIL no confirmed stop within 5s" % target)
                if self.settled_after(0., .12):
                    if target != "B" and (target == "C" or self.single_pass_leg(target)):
                        actual = self.departure_localization()
                        distance = math.dist(actual[:2], endpoint[:2])
                        if not distance <= self.station_xy_tolerance:
                            raise ValueError(f"{target} stopped outside arrival zone at {distance:.3f}m")
                        if target == "C":
                            if not self.clearance or not math.isfinite(self.clearance.penalty([actual])):
                                raise ValueError("C stopped without sufficient map footprint clearance")
                            reason = self.c_scan_hold_reason()
                            if reason:
                                # 保持零速，下一个定时周期重新检查定位、地图和雷达。
                                self.get_logger().warning(f"C departure held; {reason}", throttle_duration_sec=.5)
                                self.publish_state()
                                return
                        self.get_logger().info(f"{target} stopped pose={actual} distance={distance:.3f}m "
                                               f"entry_distance={self.entry_distance}")
                    else:
                        self.check_station_pose(target, endpoint)
                    self.station_wait = None
                    self.complete_station(target)
            except LocalizationUnavailable:
                pass  # 保持停车，等下一帧定位；上面的五秒期限仍然有效。
            except Exception as exc:
                self.station_wait = None
                self.machine.fail(str(exc))
            self.publish_state()
            return
        if self.tick_braking_arrival():
            self.publish_state()
            return
        if self.tick_reverse_departure():
            self.publish_state()
            return
        if self.departure_wait is not None:
            target, since = self.departure_wait
            self.straight_pub.publish(Twist())
            now = time.monotonic()
            if now-since > 5.:
                self.departure_wait = None
                self.machine.fail("Departure did not settle before turning")
            elif now-self.odom_received < .75 and self.measured_speed < .02:
                if self.departure_still_since is None:
                    self.departure_still_since = now
                elif now-self.departure_still_since >= .8:
                    self.departure_wait = None
                    self.send(target, departure_done=True)
            else:
                self.departure_still_since = None
        if self.straight is not None:
            self.tick_straight()
        self.check_braking_arrival()
        # QR1 recognition is optional after the deadline: use the competition
        # fallback task CAB -> laboratory 3 so the mission does not stall.
        now = self.now_seconds()
        if (self.machine.state == "QR1" and self.machine.task is None
                and now >= self.machine.deadline):
            if os.getenv("PHARMACY_VISION", "true").lower() in ("false", "0"):
                self.say("无视觉测试，按CAB任务前往3号化验区")
            else:
                self.say("五秒未识别到二维码，按CAB任务前往3号化验区")
        self.send(self.machine.tick(now))
        self.publish_state()

    def tick_dock(self):
        now = time.monotonic()
        msg = Twist()
        try:
            if now - self.dock_started > 14.:
                raise ValueError("B docking timeout")
            if now - self.scan_received > .3 or now - self.odom_received > .25:
                raise ValueError("B docking feedback stale")
            x, y, yaw = self.dock_pose()
            tx, ty, goal_yaw, sign = self.dock_goal
            if not getattr(self, "dock_moving", False):
                if not self.settled_after(self.dock_started, .35):
                    self.straight_pub.publish(msg)
                    return
                self.dock_moving = True
            cs, sn = math.cos(goal_yaw), math.sin(goal_yaw)
            remaining = sign * ((tx-x)*cs + (ty-y)*sn)
            lateral = -(x-tx)*sn + (y-ty)*cs
            heading = math.remainder(yaw-goal_yaw, math.tau)
            stop_distance = self.measured_speed*self.stop_response + self.measured_speed**2/(2*self.deceleration)
            if remaining <= max(.025, stop_distance + .015):
                self.station_wait = ("B", (tx, ty, goal_yaw), now)
                self.dock_goal = self.dock_started = None
                self.dock_moving = False
            else:
                speed = self.tracking_vehicle["b_station_approach_speed"]
                speed = min(speed, max(.055, remaining * .7))
                bound = speed / self.tracking_vehicle["minimum_turning_radius"]
                angular = -1.3*(heading + .25*self.measured_yaw_rate) - sign*1.6*lateral
                angular = max(-bound, min(bound, angular))
                travel = max(.09, stop_distance + .04)
                duration = travel / speed
                mid = yaw + .5*angular*duration
                future = (x + sign*travel*math.cos(mid), y + sign*travel*math.sin(mid),
                          yaw + angular*duration)
                if not getattr(self, "dock_logged_at", 0.) or now - self.dock_logged_at >= .4:
                    self.dock_logged_at = now
                    self.get_logger().info(f"B docking pose={(x,y,yaw)} remaining={remaining:.3f} "
                                           f"lateral={lateral:.3f} yaw_error={heading:.3f}")
                clear_map = self.clearance is not None and math.isfinite(
                    self.clearance.penalty([(x, y, yaw), future]))
                if not clear_map and math.hypot(tx-x, ty-y) <= self.b_arrival_xy:
                    self.station_wait = ("B", (tx, ty, goal_yaw), now)
                    self.dock_goal = self.dock_started = None
                    self.dock_moving = False
                    self.straight_pub.publish(msg)
                    return
                if (abs(lateral) > .1 or abs(heading) > .5 or self.clearance is None
                        or self.scan_footprint_clearance < self.minimum_scan_clearance + travel
                        or not clear_map):
                    raise ValueError(f"B docking stopped: map_clear={clear_map} "
                                     f"scan={self.scan_footprint_clearance:.3f}m required="
                                     f"{self.minimum_scan_clearance + travel:.3f}m "
                                     f"lateral={lateral:.3f}m yaw_error={heading:.3f}rad")
                msg.linear.x, msg.angular.z = sign*speed, angular
        except ValueError as exc:
            self.dock_goal = self.dock_started = None
            self.dock_moving = False
            self.machine.fail(str(exc))
        self.straight_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.end_straight()
        if node.goal:
            node.goal.cancel_goal_async()
        node.navigation.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
