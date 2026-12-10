"""Expose ROS navigation, mapping and camera state to the local workbench."""

from argparse import ArgumentParser
from datetime import datetime
from errno import EADDRINUSE
import fcntl
from ipaddress import IPv4Address, IPv4Interface
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Thread
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav2_msgs.srv import SaveMap
import numpy as np
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from .alog import adebug, aerror, ainfo, configure_logging
from .dreamview_diagnostics import NavigationTrace, age
from .dreamview_http import Telemetry, serve
from .dreamview_keyboard import CHASSIS_TOPIC, NAV_TOPIC
from .dreamview_waypoints import points_for_display, read_route, write_waypoint
from .leg_recovery import LegRecovery
from .module_settings import VISUAL
from .teleop_core import HeldKeysCommand


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def pose_values(pose):
    return [pose.position.x, pose.position.y, yaw(pose.orientation)]


def nav_points(message):
    stride = max(1, len(message.poses) // 2000)
    poses = message.poses[::stride]
    if poses and poses[-1] is not message.poses[-1]:
        poses = [*poses, message.poses[-1]]
    return [pose_values(stamped.pose) for stamped in poses]


class Dreamview(Node):
    def __init__(self, args, trace):
        super().__init__("pharmacy_dreamview")
        self.share = Path(get_package_share_directory("pharmacy_ros2"))
        self.project = Path(args.project).resolve()
        self.settings = yaml.safe_load((self.project / "config/dreamview.yaml").read_text())
        self.vehicle_file = self.project / "config/vehicle.yaml"
        self.vehicle = yaml.safe_load(self.vehicle_file.read_text())
        self.map_dir = self.project / "maps" / "recorded"
        self.map_dir.mkdir(parents=True, exist_ok=True)
        self.live = args.live
        self.managed = args.managed or args.live or args.mapping
        self.selected = "competition"
        self.mode = "mapping" if args.mapping else "navigation" if self.managed else "monitor"
        self.stack = None
        self.stack_transition = None
        self.start_stack_at = time.monotonic() + 2 if self.managed else None
        self.waiting_for_nodes = False
        self.camera = CvBridge()
        self.camera_sub = None
        self.camera_process = None
        self.camera_stop_at = None
        self.camera_at = self.scan_at = self.odom_at = 0.0
        self.camera_attempt_at = 0.0
        self.local_at = 0.0
        self.speed = None
        self.yaw_rate = None
        self.tf_age = None
        self.nav_trace = trace
        self.action_seq = 0
        self.sample_at = 0.0
        self.nav_input = self.forwarded = self.applied = self.chassis_feedback = None
        self.stationary_since = None
        self.map_grid = None
        self.map_revision = 0
        self.map_stamp = None
        self.initial_stamp = None
        self.amcl_stamp = None
        self.map_pose = None
        self.pending = None
        self.recovery = LegRecovery()
        self.leg_name = ""
        self.stop_reason = ""
        self.planned_path = None
        self.plan_start = None
        self.plan_target = None
        self.goal_handle = None
        self.cancel_pending = False
        self.guard_cancel = False
        self.job = None
        self.pose_buffer = Buffer()
        self.listener = TransformListener(self.pose_buffer, self)
        self.web = Telemetry(int(self.settings["trace_points"]))
        self.keyboard = HeldKeysCommand()
        self.keyboard_active = False
        if self.live:
            self.chassis_command = self.create_publisher(Twist, CHASSIS_TOPIC, 1)
            self.create_subscription(Twist, NAV_TOPIC, self.forward_nav_command, 1)
            self.create_subscription(Twist, "/pharmacy/chassis_cmd", self.receive_applied, 1)
            self.create_subscription(String, "/pharmacy/chassis_feedback", self.receive_chassis_feedback, 1)
            self.create_timer(.05, self.tick_keyboard)
        self.compute = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.follow = ActionClient(self, FollowPath, "/follow_path")
        self.saver = self.create_client(SaveMap, "/map_saver/save_map")
        self.task_start = self.create_client(Trigger, "/pharmacy/start")
        self.task_stop = self.create_client(Trigger, "/pharmacy/stop")
        self.initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.create_subscription(OccupancyGrid, "/map", self.receive_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, "/scan", self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.receive_amcl, 5)
        for topic, field in (("/plan", "plan"), ("/received_global_plan", "local"),
                             ("/pharmacy/commanded_path", "mission_plan")):
            self.create_subscription(NavPath, topic, lambda msg, f=field: self.on_path(f, msg), 5)
        self.create_subscription(Log, "/rosout", self.receive_log, qos_profile_sensor_data)
        self.create_subscription(String, "/pharmacy/state", self.receive_task, 5)
        self.create_timer(.1, self.tick)
        self.update(mode=self.mode, selected=self.selected, maps=self.maps(), live=self.live,
                    managed=self.managed, job=None, pending=False, can_drive=False, can_save=False,
                    camera_topic=self.settings["camera_topic"], camera_supported=True,
                    camera_enabled=False, camera_stopping=False)
        if self.mode == "navigation":
            self.load_waypoints()

    def update(self, **fields):
        with self.web.lock:
            self.web.state.update(fields)

    def note(self, message, level="INFO", source="dreamview"):
        with self.web.lock:
            self.web.logs.append({"time": datetime.now().strftime("%H:%M:%S"),
                                  "level": level, "source": source, "message": message})
        output = {"ERROR": aerror, "DEBUG": adebug}.get(level, ainfo)
        output("[%s] %s", source, message)

    def status(self, message, error=False):
        self.update(status=message)
        self.note(message, "ERROR" if error else "INFO")

    def receive_log(self, message):
        levels = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "ERROR"}
        if self.pending and message.level >= 30 and message.name.rsplit(".", 1)[-1] in {
            "amcl", "c30d_chassis", "controller_server", "planner_server", "local_costmap",
            "global_costmap", "pharmacy_lidar", "pharmacy_laser_odometry",
        }:
            self.nav_trace.record("ros_warning", action=self.action_seq,
                                  node=message.name, level=message.level, message=message.msg)
        self.note(message.msg, levels.get(message.level, "INFO"), message.name)

    def receive_scan(self, message):
        if message.ranges:
            self.scan_at = time.monotonic()

    def receive_odom(self, message):
        now = time.monotonic()
        gap = now - self.odom_at
        self.odom_at = now
        twist = message.twist.twist
        speed = twist.linear.x
        self.speed = speed if math.isfinite(speed) else None
        self.yaw_rate = twist.angular.z if math.isfinite(twist.angular.z) else None
        if abs(speed) <= .025 and abs(twist.angular.z) <= .08:
            if self.stationary_since is None or gap > .5:
                self.stationary_since = now
        else:
            self.stationary_since = None

    def forward_nav_command(self, message):
        now = time.monotonic()
        self.nav_input = self.command_sample(message, now)
        if self.pending == "mission" or (
                self.pending == "driving" and self.goal_handle and not self.cancel_pending):
            if self.ready(now):
                self.chassis_command.publish(message)
                self.forwarded = self.nav_input

    @staticmethod
    def command_sample(message, now):
        values = (message.linear.x, message.angular.z)
        return [now, *(value if math.isfinite(value) else None for value in values)]

    def receive_applied(self, message):
        self.applied = self.command_sample(message, time.monotonic())

    def receive_chassis_feedback(self, message):
        try:
            feedback = json.loads(message.data)
            self.chassis_feedback = [time.monotonic(), {
                key: feedback.get(key) for key in
                ("voltage", "gyro_w", "encoder_w", "tx_steering_angle", "yaw_disagreement")}]
        except (AttributeError, ValueError):
            return

    def navigation_sample(self, now):
        return dict(pose=self.map_pose, odom=[self.speed, self.yaw_rate],
                    scan_age_s=age(now, self.scan_at), odom_age_s=age(now, self.odom_at),
                    tf_age_s=self.tf_age, nav_input=self.nav_input, forwarded=self.forwarded,
                    applied=self.applied, chassis_feedback=self.chassis_feedback)

    def unready_inputs(self, now):
        timeout = self.settings["telemetry_timeout"]
        missing = []
        for name, ok in (
            ("navigation_stack", self.mode == "navigation" and self.stack),
            ("map", self.map_grid is not None), ("map_to_base_tf", self.map_pose is not None),
            ("scan", now - self.scan_at < timeout), ("odom", now - self.odom_at < timeout),
            ("initial_pose", self.initial_stamp is not None),
            ("tf_after_initial_pose", self.map_stamp is not None and self.initial_stamp is not None
             and self.map_stamp >= self.initial_stamp),
            ("amcl_after_initial_pose", self.amcl_stamp is not None and self.initial_stamp is not None
             and self.amcl_stamp >= self.initial_stamp),
            ("planner_action", self.compute.server_is_ready()),
            ("controller_action", self.follow.server_is_ready()),
        ):
            if not ok:
                missing.append(name)
        return missing

    def keyboard_unavailable_reason(self, now):
        if not self.stack or self.stack.poll() is not None:
            return "驱动未运行"
        if self.pending or self.job or self.stack_transition:
            return "任务或地图切换中"
        if now - self.scan_at >= .5:
            return "雷达数据超时"
        if now - self.odom_at >= .5 or self.speed is None:
            return "里程计数据超时"
        if not self.chassis_command.get_subscription_count():
            return "底盘驱动未连接"
        return ""

    def tick_keyboard(self):
        reason = self.keyboard_unavailable_reason(time.monotonic())
        active, keys, paused = self.web.keyboard.set_available(not reason)
        if active or self.keyboard_active:
            self.keyboard.update(keys)
            message = Twist()
            message.linear.x, message.angular.z = self.keyboard.velocity()
            if message.linear.x:
                self.stationary_since = None
            self.chassis_command.publish(message)
        if reason and self.keyboard_active:
            self.note("键盘驾驶已退出：" + reason, "WARN")
        self.keyboard_active = active
        self.update(keyboard_available=not reason, keyboard_active=active,
                    keyboard_paused=paused, keyboard_reason=reason)

    def release_keyboard(self):
        self.web.keyboard.set_available(False)
        if self.keyboard_active:
            self.chassis_command.publish(Twist())
            self.keyboard_active = False

    def receive_amcl(self, message):
        if message.header.frame_id == "map":
            self.amcl_stamp = Time.from_msg(message.header.stamp).nanoseconds

    def receive_task(self, message):
        try:
            task = json.loads(message.data)
        except ValueError:
            return
        self.update(task=task)
        if not self.live or self.mode != "navigation":
            return
        state = task.get("state")
        if state in ("MOVING", "QR1", "QR2", "BUSY_WAIT"):
            if self.pending in (None, "mission_starting") and self.ready(time.monotonic()) and self.web.keyboard.suspend_if_idle():
                self.pending = "mission"
                self.reset_plan()
            if self.pending == "mission":
                self.status(f"任务 {state} · {task.get('target') or task.get('position')}")
        elif state in ("DONE", "ERROR", "STOPPED") and self.pending in ("mission", "mission_starting", "mission_stopping"):
            self.chassis_command.publish(Twist())
            self.pending = None
            self.status(task.get("error") or f"任务 {state}", state == "ERROR")

    def mission_command(self, start):
        client = self.task_start if start else self.task_stop
        if start:
            if not (self.live and self.ready(time.monotonic()) and not self.pending
                    and client.service_is_ready() and self.web.keyboard.suspend_if_idle()):
                raise ValueError("请确认实车定位、任务节点就绪并退出键盘驾驶")
            self.reset_plan()
        else:
            self.chassis_command.publish(Twist())
        phase = "mission_starting" if start else "mission_stopping"
        self.pending = phase
        def replied(future):
            if self.pending != phase:
                return
            try:
                result = future.result()
                if not result.success:
                    raise ValueError(result.message)
                self.pending = "mission" if start else None
                self.status(result.message)
            except Exception as exc:
                self.pending = None if start else "mission_stopping"
                self.status(str(exc), True)
        client.call_async(Trigger.Request()).add_done_callback(replied)

    def receive_map(self, message):
        if self.stack_transition or self.start_stack_at:
            return
        info = message.info
        if not info.width or not info.height or info.width * info.height != len(message.data):
            return
        grid = np.asarray(message.data, dtype=np.int8).reshape((info.height, info.width))
        metadata = {"width": info.width, "height": info.height, "resolution": info.resolution,
                    "origin": pose_values(info.origin)}
        if (self.map_grid is not None and metadata == self.map_grid[0]
                and np.array_equal(grid, self.map_grid[1])):
            return
        from .keepout import keepout_cells
        blocked = (keepout_cells(grid, info.resolution, metadata["origin"])
                   if self.mode == "navigation" else np.zeros(grid.shape, dtype=bool))
        self.keepout_grid = blocked
        self.map_grid = metadata, grid
        inverted = grid[::-1]
        gray = np.clip(193 - inverted.astype(np.int16) * 1.65, 28, 193).astype(np.uint8)
        image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        image[inverted < 0] = (37, 30, 25)
        image[blocked[::-1]] = (63, 57, 225)
        ok, encoded = cv2.imencode(".png", image)
        if ok:
            with self.web.lock:
                self.map_revision += 1
                self.web.map_png = encoded.tobytes()
                self.web.state["map"] = dict(metadata, revision=self.map_revision)

    def set_camera(self, enabled):
        if type(enabled) is not bool:
            raise ValueError("相机开关参数无效")
        if enabled == (self.camera_sub is not None):
            return
        if self.camera_stop_at is not None:
            raise ValueError("相机仍在关闭")
        if enabled:
            topic = self.settings["camera_topic"]
            self.camera_sub = self.create_subscription(
                Image, topic, self.receive_camera, qos_profile_sensor_data)
            self.camera_attempt_at = 0.0
            try:
                if self.managed:
                    executable = Path(get_package_prefix("v4l2_camera")) / "lib/v4l2_camera/v4l2_camera_node"
                    args = [str(executable), "--ros-args", "-r", "__node:=pharmacy_camera",
                            "-r", f"image_raw:={topic}", "-p", f"video_device:={VISUAL['camera_device']}"]
                    for key in ("image_size", "pixel_format", "output_encoding", "camera_frame_id"):
                        args.extend(("-p", f"{key}:={VISUAL[key]}"))
                    self.camera_process = subprocess.Popen(args, start_new_session=True)
            except Exception as error:
                self.set_camera(False)
                self.update(camera_error="相机启动失败")
                self.note(f"相机启动失败：{error}", "ERROR")
                return
            self.update(camera_enabled=True, camera_error="")
            return

        self.destroy_subscription(self.camera_sub)
        self.camera_sub = None
        if self.camera_process and self.camera_process.poll() is None:
            self.camera_process.terminate()
            self.camera_stop_at = time.monotonic() + 2
        with self.web.lock:
            self.web.camera = None
            self.web.state.update(camera_enabled=False, camera_stopping=self.camera_stop_at is not None)

    def update_camera(self, now):
        process = self.camera_process
        if process and process.poll() is not None:
            self.camera_process = None
            self.camera_stop_at = None
            self.update(camera_stopping=False)
            if self.camera_sub is not None:
                self.set_camera(False)
                self.update(camera_error="相机已退出")
                self.note(f"相机进程退出（{process.returncode}）", "ERROR")
        elif self.camera_stop_at is not None and now >= self.camera_stop_at:
            process.kill()
        if now - self.camera_at > self.settings["telemetry_timeout"]:
            with self.web.lock:
                self.web.camera = None

    def stop_camera(self):
        process = self.camera_process
        if process and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def receive_camera(self, message):
        if self.camera_sub is None:
            return
        now = time.monotonic()
        if now - self.camera_attempt_at < 1 / self.settings["camera_fps"]:
            return
        self.camera_attempt_at = now
        try:
            image = self.camera.imgmsg_to_cv2(message, "bgr8")
            if image.shape[1] > self.settings["camera_width"]:
                scale = self.settings["camera_width"] / image.shape[1]
                image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", image,
                                   [cv2.IMWRITE_JPEG_QUALITY, self.settings["camera_jpeg_quality"]])
            if ok:
                self.camera_at = now
                with self.web.lock:
                    self.web.camera = jpeg.tobytes()
        except Exception as error:
            self.get_logger().warn(f"Camera conversion: {error}", throttle_duration_sec=5.0)

    def on_path(self, field, message):
        if field == "plan" and self.managed:
            return
        if field == "mission_plan":
            field = "plan"
            if message.header.frame_id == "map":
                self.nav_trace.record("mission_path", path=nav_points(message))
        frame = message.header.frame_id
        if not frame:
            return
        points = nav_points(message)
        if frame != "map":
            # RPP publishes the pruned plan in base_link at the controller pose stamp.
            try:
                transform = self.pose_buffer.lookup_transform(
                    "map", frame, Time.from_msg(message.header.stamp)).transform
            except TransformException:
                return
            rotation = yaw(transform.rotation)
            c, s = math.cos(rotation), math.sin(rotation)
            points = [[transform.translation.x + c * x - s * y,
                       transform.translation.y + s * x + c * y, heading + rotation]
                      for x, y, heading in points]
        if field == "local":
            self.local_at = time.monotonic()
        self.update(**{field: points})

    def maps(self):
        recorded = sorted(path.name for path in self.map_dir.iterdir()
                          if path.is_dir() and not path.name.startswith(".")
                          and (path / "map.yaml").is_file())
        return ["competition", *recorded]

    def map_file(self):
        if self.selected == "competition":
            return self.project / "maps/competition.yaml"
        return self.map_dir / self.selected / "map.yaml"

    def waypoint_file(self):
        if self.selected == "competition":
            return self.project / "config/route.yaml"
        return self.map_file().with_name("route.yaml")

    def load_waypoints(self):
        try:
            route = read_route(self.waypoint_file())
            points = points_for_display(route, self.vehicle["base_frame"],
                                        self.vehicle.get("body_center_ahead_of_axle", 0.0))
        except (OSError, ValueError, yaml.YAMLError) as error:
            self.status(f"无法读取点位：{error}", True)
            points = {}
        self.update(waypoints=points)

    def can_mark(self):
        return bool(self.managed and self.mode == "navigation" and self.stack
                    and self.stack.poll() is None and self.map_grid is not None
                    and not (self.pending or self.job or self.stack_transition or self.start_stack_at))

    def can_capture(self, now):
        return bool(self.can_mark() and self.ready(now) and self.stationary_since is not None
                    and now - self.stationary_since >= .35 and now - self.odom_at < .5
                    and not self.web.keyboard.has_motion_keys())

    def save_waypoint(self, data):
        if not self.can_mark() or data.get("map_revision") != self.map_revision:
            raise ValueError("地图已切换或导航未就绪，请重新标点")
        name = data.get("name")
        if data.get("source") == "vehicle":
            if not self.can_capture(time.monotonic()):
                raise ValueError("请等定位就绪并停稳后再记录车位")
            values = self.checked_pose(dict(zip(("x", "y", "yaw"), self.map_pose)))
        elif data.get("source") == "map":
            values = self.checked_pose(data)
        else:
            raise ValueError("标点来源无效")
        # Share the legacy recorder lock so the two interfaces cannot overwrite each other.
        with (self.project / ".waypoint_recorder.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError("已有标点程序运行") from None
            write_waypoint(self.waypoint_file(), name, values, self.vehicle["base_frame"])
            self.load_waypoints()
        self.status(f"已保存 {name}：X {values[0]:.3f}，Y {values[1]:.3f}，{math.degrees(values[2]):.1f}°")

    def start_stack(self, now):
        conflicts = {"map_server", "amcl", "controller_server", "slam_toolbox", "map_saver",
                     "pharmacy_task_state", "pharmacy_lidar", "c30d_chassis",
                     "pharmacy_laser_odometry"}
        if self.mode == "navigation":
            conflicts.add("planner_server")
        active = conflicts.intersection(self.get_node_names())
        if active:
            # DDS can still report nodes briefly after their launch process exits.
            if now < self.start_stack_at + 60:
                if not self.waiting_for_nodes:
                    self.waiting_for_nodes = True
                    self.status("等待旧 ROS 节点退出：" + ", ".join(sorted(active)))
                return
            self.start_stack_at = None
            self.status("ROS 节点已运行，请先停止原启动进程：" + ", ".join(sorted(active)), True)
            return
        self.start_stack_at = None
        values = {
            "mode": self.mode, "map": self.map_file(), "preview": str(not self.live).lower(),
            "route_file": self.waypoint_file(),
            "vehicle_file": self.vehicle_file, "chassis_enabled": str(self.live).lower(),
            "chassis_port": self.settings["chassis_port"], "lidar_port": self.settings["lidar_port"],
            "use_laser_odometry": str(not self.live or self.settings["use_laser_odometry"]).lower(),
        }
        launch = ["ros2", "launch", "pharmacy_ros2", "dreamview_stack.launch.py",
                  *(f"{key}:={value}" for key, value in values.items())]
        self.stack = subprocess.Popen(launch, start_new_session=True, cwd=self.project)
        self.status("建图组件启动中" if self.mode == "mapping" else "导航启动中，请在地图上设初始位姿")

    def signal_stack(self, signum):
        if self.stack:
            try:
                os.killpg(self.stack.pid, signum)
            except ProcessLookupError:
                pass

    def stop_stack(self):
        if not self.stack:
            return
        # Give ROS launch time to finish its own SIGINT/SIGTERM escalation.
        self.signal_stack(signal.SIGINT)
        try:
            self.stack.wait(timeout=12)
        except subprocess.TimeoutExpired:
            pass
        # The launch process can exit while a stalled child still owns the group.
        self.signal_stack(signal.SIGKILL)
        self.stack.wait(timeout=2)

    def switch(self, mode, name):
        if not self.managed or self.pending or self.job or self.stack_transition or self.start_stack_at:
            raise ValueError("当前无法切换地图或模式")
        self.release_keyboard()
        self.stack_transition = (mode, name, time.monotonic())
        self.signal_stack(signal.SIGINT)
        self.reset_plan()
        self.map_grid = self.map_pose = self.initial_stamp = self.map_stamp = self.amcl_stamp = None
        self.scan_at = self.odom_at = 0.0
        self.speed = None
        self.stationary_since = None
        with self.web.lock:
            self.web.trace.clear()
            self.web.map_png = None
            self.web.state.update(map=None, pose=None, local=[], task=None, waypoints={})
        self.status("正在切换地图与导航组件")

    def update_stack(self, now):
        if self.stack_transition:
            mode, name, requested = self.stack_transition
            if self.stack and self.stack.poll() is None:
                if now - requested > 12:
                    self.signal_stack(signal.SIGKILL)
                return
            # Reap leftover nodes even if the launch process has already exited.
            self.signal_stack(signal.SIGKILL)
            self.stack = None
            self.stack_transition = None
            self.pose_buffer.clear()
            self.mode, self.selected = mode, name
            self.update(mode=mode, selected=name)
            self.start_stack_at = now + 2
            self.waiting_for_nodes = False
            if mode == "navigation":
                self.load_waypoints()
        if self.start_stack_at and now >= self.start_stack_at:
            self.start_stack(now)
        if self.stack and self.stack.poll() is not None:
            code = self.stack.returncode
            self.nav_trace.record("stack_exit", code=code, phase=self.pending, action=self.action_seq)
            self.signal_stack(signal.SIGKILL)
            self.stack = None
            self.pending = self.goal_handle = self.initial_stamp = None
            self.reset_plan()
            self.status(f"ROS 启动进程退出（{code}），请查看控制台", True)

    def update_pose(self):
        self.map_pose = None
        self.tf_age = None
        try:
            transform = self.pose_buffer.lookup_transform("map", self.vehicle["base_frame"], Time())
            stamp = Time.from_msg(transform.header.stamp).nanoseconds
            elapsed = (self.get_clock().now().nanoseconds - stamp) / 1e9
            self.tf_age = round(elapsed, 3)
            if not -2.0 <= elapsed <= self.settings["telemetry_timeout"]:
                self.update(pose=None)
                return
            tf = transform.transform
            pose = [tf.translation.x, tf.translation.y, yaw(tf.rotation)]
            if not all(math.isfinite(value) for value in pose):
                self.update(pose=None)
                return
            self.map_stamp, self.map_pose = stamp, pose
        except TransformException:
            self.update(pose=None)
            return
        with self.web.lock:
            self.web.state["pose"] = self.map_pose
            last = self.web.trace[-1] if self.web.trace else None
            if self.map_grid and (last is None or math.dist(last[:2], self.map_pose[:2]) >= .015):
                self.web.trace.append(self.map_pose)

    def fresh(self, now):
        timeout = self.settings["telemetry_timeout"]
        return bool(self.map_grid and self.map_pose and now - self.scan_at < timeout
                    and now - self.odom_at < timeout)

    def ready(self, now):
        return bool(self.mode == "navigation" and self.stack and self.fresh(now)
                    and self.initial_stamp is not None and self.map_stamp >= self.initial_stamp
                    and self.amcl_stamp is not None and self.amcl_stamp >= self.initial_stamp
                    and self.compute.server_is_ready() and self.follow.server_is_ready())

    def checked_pose(self, data):
        values = [float(data[key]) for key in ("x", "y", "yaw")]
        if not all(math.isfinite(value) for value in values) or abs(values[2]) > 2 * math.pi:
            raise ValueError("位姿坐标无效")
        if not self.map_grid:
            raise ValueError("地图尚未就绪")
        info, grid = self.map_grid
        origin = info["origin"]
        dx, dy = values[0] - origin[0], values[1] - origin[1]
        c, s = math.cos(origin[2]), math.sin(origin[2])
        x = math.floor((c * dx + s * dy) / info["resolution"])
        y = math.floor((-s * dx + c * dy) / info["resolution"])
        if not (0 <= x < info["width"] and 0 <= y < info["height"]) or grid[y, x] != 0:
            raise ValueError("请点击地图上的可通行区域")
        if self.keepout_grid[y, x]:
            raise ValueError("该点位于红色禁区，请选择有车身通行空间的位置")
        return values

    def stamp_pose(self, message, values):
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        pose = message.pose if isinstance(message, PoseStamped) else message.pose.pose
        pose.position.x, pose.position.y = values[:2]
        pose.orientation.z = math.sin(values[2] / 2)
        pose.orientation.w = math.cos(values[2] / 2)
        return message

    def reset_plan(self):
        self.planned_path = self.plan_start = self.plan_target = None
        self.update(plan=[], local=[], goal=None, can_drive=False)

    def request_plan(self, values, retry=False):
        if not self.ready(time.monotonic()) or self.pending:
            raise ValueError("请等待雷达、里程计、地图定位和 Nav2 就绪")
        self.reset_plan()
        self.plan_start = self.map_pose[:]
        self.plan_target = values
        if not retry:
            self.recovery = LegRecovery()
            self.stop_reason = ""
            self.leg_name = "(%.2f, %.2f) → (%.2f, %.2f)" % (*self.plan_start[:2], *values[:2])
        message = ComputePathToPose.Goal()
        message.goal = self.stamp_pose(PoseStamped(), values)
        message.start = self.stamp_pose(PoseStamped(), self.plan_start)
        message.planner_id, message.use_start = "GridBased", True
        self.update(goal=values)
        self.start_action(self.compute, message, "replanning" if retry else "planning")

    def recovery_failed(self, reason):
        self.pending = None
        self.reset_plan()
        self.status(f"{self.leg_name} 停车：{reason}", True)

    def check_recovery(self, now):
        if not self.ready(now):
            raise ValueError("导航数据失效：" + ", ".join(self.unready_inputs(now)))
        if now - self.scan_at > .75 or now - self.odom_at > .25:
            raise ValueError("雷达或里程计数据超时")

    def tick_recovery(self, now):
        if self.pending != "retry_wait":
            return
        self.chassis_command.publish(Twist())
        try:
            self.check_recovery(now)
            if self.recovery.stopped(now, self.stationary_since, self.odom_at):
                self.pending = None
                self.request_plan(self.plan_target, retry=True)
        except (ValueError, RuntimeError) as error:
            self.recovery_failed(str(error))

    def start_action(self, client, goal, mode):
        self.action_seq += 1
        self.pending = mode
        self.cancel_pending = self.guard_cancel = False
        self.nav_trace.record("action_start", action=self.action_seq, phase=mode,
                              map=self.selected, start=self.map_pose, target=self.plan_target)
        if mode == "driving":
            self.sample_at = 0.0
            self.nav_input = self.forwarded = None
            self.nav_trace.record("tracking_path", action=self.action_seq, path=nav_points(goal.path))
        self.status({"planning": "Nav2 正在规划", "replanning": f"{self.leg_name} 正在重规划（1/1）",
                     "driving": "Nav2 正在跟踪地图上的路线"}[mode])
        stack = self.stack
        client.send_goal_async(goal).add_done_callback(lambda future: self.on_accepted(stack, future))

    def on_accepted(self, stack, complete):
        if self.stack is not stack:
            return
        try:
            handle = complete.result()
            if not handle.accepted:
                raise ValueError("Nav2 拒绝目标")
            self.goal_handle = handle
            self.nav_trace.record("action_accepted", action=self.action_seq, phase=self.pending,
                                  goal_id=bytes(handle.goal_id.uuid).hex())
            handle.get_result_async().add_done_callback(lambda future: self.on_result(stack, future))
            if self.cancel_pending:
                self.cancel()
        except Exception as error:
            self.nav_trace.record("action_accept_error", action=self.action_seq, error=str(error))
            self.pending = None
            self.reset_plan()
            self.status(f"{self.leg_name}：{error}", True)

    def on_result(self, stack, complete):
        if self.stack is not stack:
            return
        old, self.pending = self.pending, None
        if old == "driving":
            self.chassis_command.publish(Twist())
        self.goal_handle = None
        canceled = self.cancel_pending
        self.cancel_pending = False
        try:
            response = complete.result()
            self.nav_trace.record("action_result", action=self.action_seq, phase=old,
                                  status=response.status, cancel_requested=canceled,
                                  error_code=getattr(response.result, "error_code", None),
                                  error_msg=getattr(response.result, "error_msg", None),
                                  pose=self.map_pose)
            if response.status == GoalStatus.STATUS_CANCELED or canceled:
                self.reset_plan()
                self.status(f"{self.leg_name} 停车：{self.stop_reason or '目标已取消'}")
            elif old == "driving" and response.status == GoalStatus.STATUS_ABORTED:
                now = time.monotonic()
                self.check_recovery(now)
                self.recovery.begin(now)
                self.pending = "retry_wait"
                self.planned_path = None
                self.update(plan=[], local=[], can_drive=False)
                self.status(f"{self.leg_name} 跟踪失败，等待停稳后重规划")
            elif response.status != GoalStatus.STATUS_SUCCEEDED:
                raise ValueError(f"Nav2 结束本次操作（状态 {response.status}）")
            elif old in ("planning", "replanning"):
                path = response.result.path
                if path.header.frame_id != "map" or len(path.poses) < 2:
                    raise ValueError("规划器未返回有效路线")
                self.planned_path = path
                self.update(plan=nav_points(path))
                self.note(f"Nav2 path poses: {len(path.poses)}", "DEBUG")
                if old == "replanning":
                    now = time.monotonic()
                    self.check_recovery(now)
                    if not self.recovery.stopped(now, self.stationary_since, self.odom_at):
                        raise ValueError("重规划期间车辆移动")
                    self.command({"action": "drive"})
                else:
                    self.status("规划完成，可执行当前路线")
            else:
                self.planned_path = None
                self.status("Nav2 已确认到达目标")
        except Exception as error:
            self.nav_trace.record("action_error", action=self.action_seq, phase=old, error=str(error))
            self.recovery_failed(str(error))

    def cancel(self):
        if self.pending == "retry_wait":
            self.chassis_command.publish(Twist())
            return self.recovery_failed("已取消重规划")
        if self.pending:
            if not self.cancel_pending:
                self.nav_trace.record("cancel_requested", action=self.action_seq, phase=self.pending,
                                      reason="readiness_guard" if self.guard_cancel else "operator")
            self.cancel_pending = True
            if self.pending == "driving":
                self.chassis_command.publish(Twist())
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
            self.status("已请求取消 Nav2 目标")
        else:
            self.reset_plan()
            self.status("已清除选点路线")

    def save_map(self, name):
        if not isinstance(name, str) or not re.fullmatch(r"[\w-]{1,48}", name) or name == "competition":
            raise ValueError("地图名可用中文、字母、数字、下划线和连字符")
        if self.mode != "mapping" or self.job or not self.map_grid or not self.saver.service_is_ready():
            raise ValueError("建图或地图保存服务尚未就绪")
        target = self.map_dir / name
        if target.exists():
            raise ValueError("同名地图已存在")
        self.release_keyboard()
        staging = TemporaryDirectory(prefix=".saving-", dir=self.map_dir)
        request = SaveMap.Request()
        request.map_topic, request.map_url = "/map", str(Path(staging.name) / "map")
        request.image_format, request.map_mode = "pgm", "trinary"
        request.free_thresh, request.occupied_thresh = .196, .65
        self.job = "saving"
        self.status("正在保存地图 " + name)

        def saved(future):
            try:
                directory = Path(staging.name)
                if not future.result().result or not all(
                        (directory / filename).is_file() for filename in ("map.yaml", "map.pgm")):
                    raise ValueError("Nav2 未能保存地图")
                directory.rename(target)
                self.update(maps=self.maps())
                self.status("地图已保存 " + name)
            except Exception as error:
                self.status(str(error), True)
            finally:
                staging.cleanup()
                self.job = None

        self.saver.call_async(request).add_done_callback(saved)

    def command(self, data):
        action = data["action"]
        if action == "set_camera":
            return self.set_camera(data.get("enabled"))
        if action == "clear_trace":
            with self.web.lock:
                self.web.trace.clear()
            return
        if action == "cancel":
            if self.pending in ("mission", "mission_starting", "mission_stopping"):
                return self.mission_command(False)
            return self.cancel()
        if not self.managed:
            raise ValueError("当前为监看模式，需启动受工作台管理的导航")
        if action == "select_map":
            name = data.get("name")
            if name not in self.maps():
                raise ValueError("地图不存在")
            return self.switch("navigation", name)
        if action == "start_mapping":
            return self.switch("mapping", self.selected)
        if action == "finish_mapping":
            return self.switch("navigation", self.selected)
        if action == "save_map":
            return self.save_map(data.get("name"))
        if action == "save_waypoint":
            return self.save_waypoint(data)
        if self.mode != "navigation" or self.stack_transition:
            raise ValueError("请先切换到导航模式")
        if action == "start_mission":
            return self.mission_command(True)
        if action == "initial_pose":
            if self.pending or not self.stack or "amcl" not in self.get_node_names():
                raise ValueError("AMCL 尚未就绪或有任务正在运行")
            if self.web.keyboard.active():
                raise ValueError("请先退出键盘驾驶")
            message = self.stamp_pose(PoseWithCovarianceStamped(), self.checked_pose(data))
            message.pose.covariance[0] = message.pose.covariance[7] = .025
            message.pose.covariance[35] = .05
            self.initial_stamp = Time.from_msg(message.header.stamp).nanoseconds
            self.amcl_stamp = None
            self.initial.publish(message)
            with self.web.lock:
                self.web.trace.clear()
            self.reset_plan()
            return self.status("初始位姿已发送，等待 AMCL 更新")
        if action == "goal":
            if self.web.keyboard.active():
                raise ValueError("请先退出键盘驾驶")
            return self.request_plan(self.checked_pose(data))
        if action == "drive":
            if not self.live or not self.ready(time.monotonic()) or self.pending or not self.planned_path:
                raise ValueError("请先在实车模式完成定位和规划")
            delta = self.map_pose[2] - self.plan_start[2]
            if math.dist(self.map_pose[:2], self.plan_start[:2]) > .06 or abs(
                    math.atan2(math.sin(delta), math.cos(delta))) > .20:
                self.reset_plan()
                raise ValueError("小车已离开原规划起点，请重新规划")
            goal = FollowPath.Goal()
            goal.path = self.planned_path
            goal.controller_id, goal.goal_checker_id = "FollowPath", "general_goal_checker"
            if not self.web.keyboard.suspend_if_idle():
                raise ValueError("请先退出键盘驾驶")
            self.release_keyboard()
            self.start_action(self.follow, goal, "driving")

    def tick(self):
        now = time.monotonic()
        try:
            self.update_stack(now)
        except Exception as error:
            self.status(str(error), True)
        if not self.stack_transition and not self.start_stack_at:
            self.update_pose()
        ready = self.ready(now)
        if self.pending == "mission" and (not ready or not self.task_stop.service_is_ready()):
            self.mission_command(False)
            self.status("任务已请求停车：" + ", ".join(self.unready_inputs(now) or ["任务节点掉线"]), True)
        if self.pending in ("mission", "driving") and now >= self.sample_at:
            self.sample_at = now + .5
            self.nav_trace.record("tracking_sample", action=self.action_seq, ready=ready,
                                  **self.navigation_sample(now))
        if self.pending in ("driving", "replanning") and not ready and not self.guard_cancel:
            self.guard_cancel = True
            self.nav_trace.record("readiness_lost", action=self.action_seq, inputs=self.unready_inputs(now),
                                  **self.navigation_sample(now))
            self.stop_reason = "导航数据失效：" + ", ".join(self.unready_inputs(now))
            self.status(self.stop_reason, True)
            self.cancel()
        self.update_camera(now)
        if self.local_at and now - self.local_at > self.settings["telemetry_timeout"]:
            self.local_at = 0.0
            self.update(local=[])
        if not self.web.commands.empty():
            try:
                self.command(self.web.commands.get_nowait())
            except (ValueError, TypeError, KeyError, OverflowError, OSError, yaml.YAMLError) as error:
                self.status(str(error), True)
        self.tick_recovery(now)
        ready = self.ready(now)
        self.update(ready=ready, pending=bool(self.pending),
                    can_start_mission=bool(self.live and ready and not self.pending and self.task_start.service_is_ready()),
                    can_mark=self.can_mark(), can_capture=self.can_capture(now),
                    job=self.job or ("switching" if self.stack_transition or self.start_stack_at else None),
                    can_drive=bool(ready and self.live and self.planned_path and not self.pending
                                   and not self.web.keyboard.active()),
                    can_save=bool(self.mode == "mapping" and self.map_grid and not self.job
                                  and self.saver.service_is_ready()),
                    speed=self.speed if now - self.odom_at < self.settings["telemetry_timeout"] else None,
                    scan=now - self.scan_at < self.settings["telemetry_timeout"])


def wifi_interface():
    result = subprocess.run(["ip", "-j", "-4", "address", "show", "dev", "wlan0"],
                            capture_output=True, text=True, check=False)
    for device in json.loads(result.stdout or "[]"):
        for addr in device["addr_info"]:
            interface = IPv4Interface(f"{addr['local']}/{addr['prefixlen']}")
            if addr["scope"] == "global" and interface.ip.is_private:
                return interface
    return None


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--project", required=True)
    parser.add_argument("--port", type=int)
    parser.add_argument("--managed", action="store_true", help="Launch preview-mode hardware and Nav2")
    parser.add_argument("--live", action="store_true", help="Enable the chassis and click-to-drive")
    parser.add_argument("--mapping", action="store_true", help="Start directly in mapping mode")
    parser.add_argument("--lan", action="store_true", help="Allow direct browser access from this SSH client")
    args = parser.parse_args()
    listeners = {"127.0.0.1": ("127.0.0.1", None)}
    wifi = wifi_interface()
    if wifi:
        listeners[str(wifi.ip)] = (None, wifi.network)
    if args.lan:
        try:
            remote, _, local, _ = os.environ.get("SSH_CONNECTION", "").split()
            peer, address = IPv4Address(remote), IPv4Address(local)
            if any(not ip.is_private or ip.is_loopback or ip.is_link_local for ip in (peer, address)):
                raise ValueError
            listeners[str(address)] = (str(peer), wifi.network if wifi and address == wifi.ip else None)
        except ValueError:
            if not wifi:
                parser.error("--lan requires a Wi-Fi address or a direct private IPv4 SSH connection")
    log_dir = Path(args.project).resolve() / "log"
    configure_logging(log_dir)
    trace = NavigationTrace(log_dir)
    node = None
    servers = []
    try:
        rclpy.init()
        node = Dreamview(args, trace)
        trace.record("workbench_start", mode=node.mode, live=node.live)
        port = args.port or node.settings["port"]
        try:
            for bind, (client, control_network) in listeners.items():
                server = serve(node.web, node.share / "dreamview_frontend", port,
                               bind=bind, client=client, control_network=control_network, trace=trace)
                Thread(target=server.serve_forever, daemon=True).start()
                servers.append(server)
                node.note(f"Dreamview http://{bind}:{port}")
        except OSError as error:
            if error.errno != EADDRINUSE:
                raise
            print(f"Dreamview 端口已被占用（http://{bind}:{port}）。若 Dreamview 已启动，请继续使用原页面。",
                  file=sys.stderr)
            return 1
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    except Exception as error:
        trace.record("workbench_error", error=repr(error))
        raise
    finally:
        for server in servers:
            server.shutdown()
            server.server_close()
        try:
            if node is not None:
                trace.record("workbench_exit", phase=node.pending, action=node.action_seq)
                node.stop_camera()
                node.stop_stack()
                node.destroy_node()
        finally:
            trace.close()
            rclpy.try_shutdown()
