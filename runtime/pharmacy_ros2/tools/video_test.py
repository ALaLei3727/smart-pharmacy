#!/usr/bin/env python3
"""Run one autonomous lap with synchronized video-friendly telemetry."""
# 在同一时间轴上记录任务和导航数据，便于对照实车视频找到对应的控制指令。
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import yaml


class VideoTest:
    def __init__(self, root, output):
        self.root, self.output = root, output
        self.file = (output / "telemetry.jsonl").open("a", buffering=1)
        self.console = (output / "events.log").open("a", buffering=1)
        self.node = rclpy.create_node("pharmacy_video_test")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.zero = self.node.create_publisher(Twist, "/cmd_vel", 1)
        self.latest, self.received, self.saved = {}, {}, {}
        self.begin = None
        self.process = None
        self.started = False
        self.result = "NOT_STARTED"
        for topic, kind in (
            ("/odom", Odometry), ("/wheel/odom", Odometry), ("/scan", LaserScan),
            ("/cmd_vel", Twist), ("/pharmacy/cmd_vel_raw", Twist),
            ("/pharmacy/chassis_cmd", Twist),
            ("/pharmacy/chassis_feedback", String),
            ("/pharmacy/straight_tracking", String),
            ("/plan", NavPath), ("/local_plan", NavPath),
            ("/pharmacy/commanded_path", NavPath),
            ("/pharmacy/state", String), ("/pharmacy/qr_task", String),
            ("/pharmacy/lab_wait", String), ("/pharmacy/say", String),
        ):
            self.node.create_subscription(
                kind, topic, lambda msg, name=topic: self.receive(name, msg),
                10 if topic == "/pharmacy/commanded_path" else qos_profile_sensor_data)
        self.node.create_subscription(
            OccupancyGrid, "/map", self.save_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def event(self, text):
        elapsed = time.monotonic() - self.begin if self.begin is not None else 0.
        line = "[%s T+%06.1fs] %s" % (time.strftime("%H:%M:%S"), elapsed, text)
        print(line, flush=True)
        self.console.write(line + "\n")

    def write(self, topic, data):
        self.file.write(json.dumps({
            "wall_time": time.time(), "monotonic": time.monotonic(),
            "test_elapsed": time.monotonic()-self.begin if self.begin is not None else None,
            "topic": topic, "data": data,
        }, ensure_ascii=False, allow_nan=False) + "\n")

    def receive(self, topic, msg):
        now = time.monotonic()
        self.received[topic] = now
        if isinstance(msg, String):
            try:
                data = json.loads(msg.data)
            except ValueError:
                data = msg.data
            old = self.latest.get(topic)
            self.latest[topic] = data
            if old != data:
                self.write(topic, data)
                if topic in ("/pharmacy/state", "/pharmacy/say"):
                    self.event(topic + " " + str(data))
            return
        interval = 1. if isinstance(msg, LaserScan) else .2 if isinstance(msg, NavPath) else .1
        if topic != "/pharmacy/commanded_path" and now - self.saved.get(topic, -100.) < interval:
            return
        self.saved[topic] = now
        if isinstance(msg, Odometry):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            data = {"x": p.x, "y": p.y, "yaw": 2*math.atan2(q.z, q.w),
                    "v": msg.twist.twist.linear.x, "w": msg.twist.twist.angular.z}
        elif isinstance(msg, Twist):
            data = {"v": msg.linear.x, "w": msg.angular.z}
        elif isinstance(msg, LaserScan):
            data = {"frame": msg.header.frame_id, "angle_min": msg.angle_min,
                    "angle_increment": msg.angle_increment,
                    "ranges": [v if math.isfinite(v) else None for v in msg.ranges]}
        else:
            data = {"frame": msg.header.frame_id, "poses": [
                [p.pose.position.x, p.pose.position.y,
                 2*math.atan2(p.pose.orientation.z, p.pose.orientation.w)]
                for p in msg.poses]}
        self.latest[topic] = data
        self.write(topic, data)

    def save_map(self, message):
        if "map" in self.saved:
            return
        self.saved["map"] = True
        self.write("/map", {"width": message.info.width, "height": message.info.height,
                           "resolution": message.info.resolution,
                           "origin": [message.info.origin.position.x, message.info.origin.position.y],
                           "cells": list(message.data)})

    def spin(self):
        if self.process and self.process.poll() is not None:
            raise RuntimeError("启动进程已退出，请看 launch.log")
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=.005)

    def call(self, kind, name, request, timeout=4.):
        client = self.node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError("服务未就绪：" + name)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                raise RuntimeError("服务超时：" + name)
            return future.result()
        finally:
            self.node.destroy_client(client)

    def run(self, timeout, prepare_only=False):
        route = yaml.safe_load((self.root / "config/route.yaml").read_text())
        with (self.output / "launch.log").open("a") as log:
            self.process = subprocess.Popen([
                "ros2", "launch", "pharmacy_ros2", "autonomous.launch.py",
                "preview:=false", "chassis_enabled:=true", "laps:=1",
                "route_file:=" + str(self.root / "config/route.yaml"),
                "vehicle_file:=" + str(self.root / "config/vehicle.yaml"),
                "map:=" + str(self.root / "maps/competition.yaml"),
            ], stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
        self.event("准备定位与导航。此阶段尚未发任务。")
        deadline, seeded = time.monotonic()+150, False
        amcl_active, next_poll, last_seed = False, 0., 0.
        while time.monotonic() < deadline:
            self.spin()
            if not amcl_active and time.monotonic() >= next_poll:
                try:
                    response = self.call(GetState, "/amcl/get_state", GetState.Request(), timeout=1.)
                    amcl_active = response.current_state.id == 3
                except RuntimeError:
                    pass
                next_poll = time.monotonic()+2.
            if (amcl_active and time.monotonic()-last_seed >= 2.
                    and not self.buffer.can_transform("map", "base_link", Time())
                    and self.initial.get_subscription_count()
                    and self.buffer.can_transform("odom", "base_link", Time())):
                x, y, yaw = route["coordinates"]["START"]
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = "map"
                # Stamp zero requests the latest odometry instead of a future transform.
                msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
                msg.pose.pose.orientation.z = math.sin(yaw/2)
                msg.pose.pose.orientation.w = math.cos(yaw/2)
                msg.pose.covariance[0] = msg.pose.covariance[7] = .04
                msg.pose.covariance[35] = .0685
                self.initial.publish(msg)
                seeded = True
                last_seed = time.monotonic()
                self.event("已按 START 初始化定位")
            if (seeded and self.buffer.can_transform("map", "base_link", Time())
                    and all(time.monotonic()-self.received.get(t, -100.) < 1.
                            for t in ("/scan", "/odom"))):
                break
        else:
            missing = []
            if not amcl_active:
                missing.append("AMCL 未激活")
            if not self.buffer.can_transform("map", "base_link", Time()):
                missing.append("map→base_link 定位缺失")
            missing.extend(t+" 无新数据" for t in ("/scan", "/odom")
                           if time.monotonic()-self.received.get(t, -100.) >= 1.)
            raise RuntimeError("启动前置超时：" + "；".join(missing) + "，未开始行驶")
        vehicle = yaml.safe_load((self.root / "config/vehicle.yaml").read_text())
        navigation_nodes = ["planner_server", "controller_server", "bt_navigator"]
        if vehicle["model"] != "ackermann":
            navigation_nodes.append("velocity_smoother")
        for name in navigation_nodes:
            deadline = time.monotonic()+20
            while time.monotonic() < deadline:
                response = self.call(GetState, "/" + name + "/get_state", GetState.Request())
                if response.current_state.id == 3:
                    break
                self.spin()
                time.sleep(.1)
            else:
                raise RuntimeError(name + " 未激活，未开始行驶")
        if prepare_only:
            self.result = "READY"
            self.event("静止启动验证通过：定位、雷达、里程计和导航已就绪；未启动任务。")
            return
        self.event("导航就绪，3秒后起步，请开始录像；Ctrl+C 停止")
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            self.spin()
        self.begin = time.monotonic()
        self.event("测试计时开始")
        # Ensure cleanup cancels even if the start response is lost.
        self.started = True
        response = self.call(Trigger, "/pharmacy/start", Trigger.Request(), timeout=10)
        if not response.success:
            raise RuntimeError(response.message)
        printed = recorded = 0.
        while time.monotonic()-self.begin < timeout:
            self.spin()
            state = self.latest.get("/pharmacy/state", {})
            if isinstance(state, dict) and state.get("state") in ("DONE", "ERROR", "STOPPED"):
                self.result = state["state"]
                self.event("测试结束：" + str(state))
                return
            if any(time.monotonic()-self.received.get(t, -100.) > 2.
                   for t in ("/scan", "/odom", "/pharmacy/state")):
                raise RuntimeError("雷达、里程计或任务反馈中断，停止测试")
            now = time.monotonic()
            if now-recorded >= .1:
                try:
                    t = self.buffer.lookup_transform("map", "base_link", Time())
                    age = (self.node.get_clock().now().nanoseconds
                           - t.header.stamp.sec*10**9 - t.header.stamp.nanosec)/1e9
                    if not 0 <= age < 1:
                        raise RuntimeError("地图定位过期，停止测试")
                    tr = t.transform
                    pose = [tr.translation.x, tr.translation.y,
                            2*math.atan2(tr.rotation.z, tr.rotation.w)]
                    self.write("/test/map_pose", pose)
                    recorded = now
                except RuntimeError:
                    raise
                except Exception as exc:
                    raise RuntimeError("地图定位丢失") from exc
            if now-printed >= 1:
                command = self.latest.get("/cmd_vel", {})
                self.event("阶段=%s 目标=%s 速度=%.2f 转向指令=%.2f" % (
                    state.get("state"), state.get("target"),
                    command.get("v", 0.), command.get("w", 0.)))
                printed = now
        raise RuntimeError("超过本圈测试时限，停止测试")

    def close(self):
        if self.started:
            try:
                self.call(Trigger, "/pharmacy/stop", Trigger.Request(), timeout=2)
            except Exception as exc:
                self.event("停止服务：" + str(exc))
            for _ in range(10):
                self.zero.publish(Twist())
                rclpy.spin_once(self.node, timeout_sec=.02)
        if self.process:
            # Only this test's dedicated process group is terminated.
            group = self.process.pid
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(group, sig)
                except ProcessLookupError:
                    break
                deadline = time.monotonic()+2
                while time.monotonic() < deadline:
                    self.process.poll()
                    try:
                        os.killpg(group, 0)
                    except ProcessLookupError:
                        break
                    time.sleep(.1)
            self.process.wait(timeout=3)
        summary = {"result": self.result, "last_state": self.latest.get("/pharmacy/state"),
                   "elapsed": time.monotonic()-self.begin if self.begin else None,
                   "log_directory": str(self.output)}
        (self.output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        try:
            if self.begin is None:
                self.event("未开始行驶，保留启动日志，不生成轨迹对照图。")
                return
            with (self.output / "plot.log").open("w") as log:
                result = subprocess.run(
                    ["python3", str(self.root / "tools/plot_live_navigation.py"), str(self.output)],
                    stdout=log, stderr=subprocess.STDOUT, timeout=30,
                    env={**os.environ, "MPLBACKEND": "Agg"})
            if result.returncode:
                self.event("对照图未生成，原始日志已保留；详情见 plot.log")
            else:
                self.event("规划与定位对照图：" + str(self.output / "planned_vs_actual.png"))
        except Exception as exc:
            self.event("绘图失败，原始日志已保留：" + str(exc))
        finally:
            self.event("本次启动进程已关闭。日志：" + str(self.output))
            self.file.close()
            self.console.close()
            self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=int, default=240, choices=range(30, 601),
                        metavar="30..600", help="maximum lap duration in seconds")
    parser.add_argument("--prepare-only", action="store_true",
                        help="verify startup while stationary, then shut down without starting a task")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    with (root / ".video_test.lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("已有录像测试运行，请回到原窗口。")
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                cmd = (entry / "cmdline").read_bytes().split(b"\0")
            except OSError:
                continue
            if any(Path(a.decode(errors="replace")).name in {
                "c30d_driver_node", "c30d_driver_node.py", "keyboard_teleop.py",
                "lslidar_driver_node", "map_server", "amcl",
            } for a in cmd if a):
                raise SystemExit("仍有底盘/手动/定位节点运行，不能重复启动；请先结束原会话。")
        output = root / "logs" / ("video_test_" + time.strftime("%Y%m%d_%H%M%S") + "_" + str(os.getpid()))
        output.mkdir(parents=True)
        for name in ("config/route.yaml", "config/vehicle.yaml", "maps/competition.yaml"):
            shutil.copy2(root / name, output / Path(name).name)
        (root / "logs/latest_video_test.txt").write_text(str(output) + "\n")
        def interrupted(signum, frame):
            raise KeyboardInterrupt
        rclpy.init(args=[])
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupted)
        test = VideoTest(root, output)
        try:
            test.run(args.timeout, prepare_only=args.prepare_only)
        except KeyboardInterrupt:
            test.result = "USER_STOP"
            test.event("收到停止指令")
        except Exception as exc:
            test.result = "ERROR"
            test.event("测试异常：" + str(exc))
        finally:
            # A second Ctrl+C must not interrupt motor-stop and process cleanup.
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, signal.SIG_IGN)
            test.close()
            if rclpy.ok():
                rclpy.shutdown()
        return 0 if test.result in ("DONE", "READY") else 1


if __name__ == "__main__":
    raise SystemExit(main())
