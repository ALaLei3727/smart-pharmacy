#!/usr/bin/env python3
"""Bounded, isolated turn check without navigation or a task controller."""
# 把给定半径和速度对应的偏航角速度与底盘反馈对照，检查实际转弯响应。
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from std_msgs.msg import String


def summarize(rows, expected_w):
    active = [row for row in rows if abs(row["command_v"]) > .08
              and abs(row["command_w"] - expected_w) < .03
              and row["gyro_ready"]]
    result = {"samples": len(active), "requested_w": expected_w}
    if active:
        for key in ("encoder_v", "encoder_w", "gyro_w", "command_v",
                    "command_w", "voltage"):
            result[key] = sum(row[key] for row in active) / len(active)
        result["yaw_response_ratio"] = (
            result["gyro_w"] / expected_w if expected_w else None)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--direction", choices=("left", "right", "straight"), default="left")
    parser.add_argument("--radius", type=float, default=.35, choices=(.17, .20, .35),
                        help="Requested turn radius in meters in yaw-rate mode")
    parser.add_argument("--steering-deg", type=float, default=None,
                        help="Direct C30D front-wheel angle for the lifted test")
    parser.add_argument("--drive", action="store_true",
                        help="Explicitly enable the bounded turn test")
    parser.add_argument("--duration", type=float, default=10.,
                        help="Turn duration in seconds (default: 10, maximum: 30)")
    parser.add_argument("--speed", type=float, default=.15,
                        help="Requested speed in m/s (default: 0.15, maximum: 0.45); turns remain limited")
    parser.add_argument("--fast-turn", action="store_true",
                        help="Explicitly allow up to 0.45 m/s in the isolated turn test")
    args = parser.parse_args()
    if not 0. < args.duration <= 30. or not 0. < args.speed <= .45:
        parser.error("duration must be in (0, 30] and speed in (0, 0.45]")
    root = Path(__file__).resolve().parents[1]
    vehicle = yaml.safe_load((root / "config" / "vehicle.yaml").read_text())
    serial_port = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C2C058772-if00"
    output = root / "logs" / ("fixed_turn_" + time.strftime("%Y%m%d_%H%M%S"))
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("pharmacy_fixed_turn_check")
    publisher = node.create_publisher(Twist, "/pharmacy/fixed_turn_cmd", 10)
    rows = []
    last = [None]
    log = (output / "feedback.jsonl").open("w", buffering=1)

    def receive(message):
        data = json.loads(message.data)
        data["received_monotonic"] = time.monotonic()
        rows.append(data)
        last[0] = data
        log.write(json.dumps(data) + "\n")

    node.create_subscription(String, "/pharmacy/chassis_feedback", receive, 10)
    driver_log = (output / "driver.log").open("w")
    process = None
    zero = Twist()
    try:
        # Serial exclusivity rejects this probe if another driver owns the car.
        process = subprocess.Popen([
            sys.executable, "-u", str(root / "pharmacy_ros2/c30d_driver_node.py"),
            "--ros-args",
            "-p", "port:=" + serial_port,
            "-p", "use_gyro_heading:=true", "-p", "gyro_sign:=1.0",
            "-p", "publish_tf:=false",
            "-p", "wheelbase:=" + str(vehicle["wheelbase"]),
            "-p", "max_steering_angle:=" + str(vehicle["max_steering_angle"]),
            "-p", "direct_steering_angle_mode:=" + (
                "true" if args.steering_deg is not None else "false"),
            "-p", "minimum_turning_radius:=" + str(
                max(args.radius, vehicle["minimum_turning_radius"])),
            "-p", "max_angular_speed:=" + ("3.0" if args.fast_turn else "1.0"),
            "-p", "max_linear_speed:=0.45",
            "-p", "linear_slew_rate:=0.45",
            "-p", "max_lateral_acceleration:=" + ("1.2" if args.fast_turn else "0.14"),
            "-p", "max_turn_speed:=" + ("0.45" if args.fast_turn else "0.20"),
            "-p", "curvature_slew_rate:=3.0",
            "-p", "min_inner_wheel_speed:=0.035",
            "-r", "/cmd_vel:=/pharmacy/fixed_turn_cmd",
        ], stdin=subprocess.DEVNULL, stdout=driver_log, stderr=subprocess.STDOUT)
        print("Log: " + str(output), flush=True)

        def spin_zero(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                publisher.publish(zero)
                rclpy.spin_once(node, timeout_sec=.04)
                if process.poll() is not None:
                    raise RuntimeError("Driver exited; inspect driver.log")

        # Process startup and DDS discovery are separate from sensor
        # calibration; wait for fresh calibrated feedback rather than a sleep.
        deadline = time.monotonic() + 25.
        next_status = 0.
        while True:
            publisher.publish(zero)
            rclpy.spin_once(node, timeout_sec=.04)
            now = time.monotonic()
            if process.poll() is not None:
                driver_log.flush()
                detail = (output / "driver.log").read_text(errors="replace")[-2000:]
                raise RuntimeError("Driver exited; no motion issued:\n" + detail)
            if (last[0] and last[0]["gyro_ready"]
                    and now - last[0]["received_monotonic"] < .5
                    and publisher.get_subscription_count() > 0):
                print("Gyro calibrated; command connection ready.", flush=True)
                break
            if now >= next_status:
                status = "waiting for driver feedback" if not last[0] else (
                    "calibrating gyro: keep vehicle still; frames=%d" % len(rows))
                print(status, flush=True)
                next_status = now + 2.
            if now >= deadline:
                detail = "no feedback received" if not last[0] else json.dumps(last[0])
                raise RuntimeError(
                    "Calibration not ready after 25 seconds; no motion issued. "
                    "Latest feedback: " + detail)
        if not args.drive:
            print("Stationary check only; no motion issued.", flush=True)
            return
        speed = args.speed
        if args.steering_deg is not None:
            angle = math.radians(abs(args.steering_deg))
            omega = 0. if args.direction == "straight" else (
                angle if args.direction == "left" else -angle)
            unit = "rad steering angle"
        else:
            omega = (0. if args.direction == "straight" else
                     (1. if args.direction == "left" else -1.) * speed / args.radius)
            unit = "rad/s yaw rate"
        print("Fixed %s turn: %.2f m/s, %.3f %s, %.1f seconds; Ctrl+C stops."
              % (args.direction, speed, omega, unit, args.duration), flush=True)
        target = Twist()
        target.linear.x, target.angular.z = speed, omega
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Driver exited")
            if not last[0] or time.monotonic() - last[0]["received_monotonic"] > .5:
                raise RuntimeError("Feedback stale; stopping")
            publisher.publish(target)
            rclpy.spin_once(node, timeout_sec=.04)
        spin_zero(2.)
        result = summarize(rows, omega)
        result["requested_radius"] = args.radius
        result["direction"] = args.direction
        result["duration"] = args.duration
        result["requested_speed"] = speed
        result["requested_steering_deg"] = args.steering_deg
        result["fast_turn"] = args.fast_turn
        (output / "summary.json").write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2), flush=True)
        if result["samples"] < 5:
            raise RuntimeError("Not enough steady-turn samples; result is inconclusive")
    finally:
        if process is not None:
            for _ in range(5):
                publisher.publish(zero)
                rclpy.spin_once(node, timeout_sec=.02)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=3)
        log.close()
        driver_log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
