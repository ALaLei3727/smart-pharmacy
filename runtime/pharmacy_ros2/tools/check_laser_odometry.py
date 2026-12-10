"""Stationary integration check, with an explicit lifted-wheel spin option."""
# 架空时车轮可转而车身静止，利用这个差异可以分别观察轮速与激光里程计的响应。
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wheel-spin", action="store_true",
                        help="Lifted vehicle only: turn wheels at 0.06 m/s for 2 seconds")
    args = parser.parse_args()
    root = Path.home() / "pharmacy_ros2"
    output = root / "logs" / ("laser_odometry_check_" + time.strftime("%Y%m%d_%H%M%S"))
    output.mkdir(parents=True)
    processes, logs = [], []
    rclpy.init()
    node = rclpy.create_node("stationary_laser_odometry_check")
    command = node.create_publisher(Twist, "/cmd_vel", 1)
    samples = {topic: [] for topic in ("/scan", "/odom", "/wheel/odom")}
    subscriptions = []
    for topic, kind in (("/scan", LaserScan), ("/odom", Odometry),
                        ("/wheel/odom", Odometry)):
        subscriptions.append(node.create_subscription(
            kind, topic, lambda msg, name=topic: samples[name].append(
                (time.monotonic(), msg)), qos_profile_sensor_data))

    def start(arguments, name):
        log = (output / (name + ".log")).open("w")
        logs.append(log)
        processes.append(subprocess.Popen(
            ["ros2", "launch", "pharmacy_ros2"] + arguments,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True))

    try:
        existing = subprocess.check_output(["ps", "-eo", "args"], text=True)
        if any(name in existing for name in (
                "/lib/pharmacy_ros2/c30d_driver_node",
                "/lib/lslidar_driver/lslidar_driver_node",
                "/lib/rf2o_laser_odometry/rf2o_laser_odometry_node")):
            raise RuntimeError("Existing drivers found; refusing duplicates")
        start(["c30d.launch.py", "chassis_enabled:=true",
               "chassis_max_speed:=" + ("0.08" if args.wheel_spin else "0.0"),
               "chassis_max_angular_speed:=0.0",
               "use_laser_odometry:=true"], "chassis")
        start(["navigation.launch.py", "localization_only:=true",
               "use_laser_odometry:=true"], "localization")
        start(["lidar.launch.py"], "lidar")
        begin = time.monotonic()
        while time.monotonic() - begin < 30:
            rclpy.spin_once(node, timeout_sec=.1)
            if any(process.poll() is not None for process in processes):
                raise RuntimeError("A launch process exited")
        report = {}
        for topic, entries in samples.items():
            if not entries or time.monotonic() - entries[-1][0] > 1:
                raise RuntimeError("Missing or stale " + topic)
            report[topic] = {"count": len(entries),
                             "publishers": node.count_publishers(topic)}
            if topic != "/scan":
                positions = [(msg.pose.pose.position.x, msg.pose.pose.position.y)
                             for _, msg in entries]
                if not all(math.isfinite(v) for p in positions for v in p):
                    raise RuntimeError("Nonfinite " + topic)
                x0, y0 = positions[0]
                drift = max(math.hypot(x-x0, y-y0) for x, y in positions)
                report[topic]["stationary_max_drift_m"] = drift
                if topic == "/odom" and (drift > .05 or
                                        report[topic]["publishers"] != 1):
                    raise RuntimeError("Laser odometry drift or duplicate publisher")
        if args.wheel_spin:
            initial = {name: entries[-1][1].pose.pose.position
                       for name, entries in samples.items() if name != "/scan"}
            print("Lifted-wheel check: 0.06 m/s for 2 seconds; then STOP", flush=True)
            start_time = time.monotonic()
            while time.monotonic() - start_time < 4:
                elapsed = time.monotonic() - start_time
                msg = Twist()
                if elapsed < 2:
                    msg.linear.x = .06
                command.publish(msg)
                rclpy.spin_once(node, timeout_sec=.025)
                time.sleep(.025)
            displacement = {}
            for name, old in initial.items():
                end = samples[name][-1][1].pose.pose.position
                displacement[name] = math.hypot(end.x-old.x, end.y-old.y)
            report["lifted_wheel_spin_displacement_m"] = displacement
            (output / "result.json").write_text(json.dumps(report, indent=2))
            if displacement["/wheel/odom"] < .03 or displacement["/odom"] > .04:
                raise RuntimeError("Wheel/laser independence check failed: " +
                                   str(displacement))
        (output / "result.json").write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
        print("PASS; logs: " + str(output), flush=True)
    finally:
        for _ in range(10):
            command.publish(Twist())
            rclpy.spin_once(node, timeout_sec=.02)
        telemetry = {}
        for topic, entries in samples.items():
            if topic == "/scan":
                continue
            telemetry[topic] = [
                {"monotonic": stamp,
                 "x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
                 "yaw": 2*math.atan2(msg.pose.pose.orientation.z,
                                    msg.pose.pose.orientation.w),
                 "v": msg.twist.twist.linear.x, "w": msg.twist.twist.angular.z}
                for stamp, msg in entries]
        (output / "odometry_samples.json").write_text(json.dumps(telemetry))
        for process in reversed(processes):
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    process.wait(timeout=4)
                    break
                except subprocess.TimeoutExpired:
                    continue
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
