#!/usr/bin/env python3
"""Minimal ROS 2 serial bridge for the WHEELTEC C30D chassis."""

import time
import fcntl
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String

from pharmacy_ros2.c30d_protocol import (
    FEEDBACK_SIZE,
    HEADER,
    TAIL,
    command_frame,
    limited_wire_yaw,
    parse_feedback,
)
from pharmacy_ros2.ackermann_control import (
    DirectionGate,
    compensate_steering,
    curvature_feedback,
    limit_command,
    steering_angle_for_yaw_rate,
)
from pharmacy_ros2.heading_feedback import HeadingFeedback


class C30DDriver(Node):
    def __init__(self):
        super().__init__("c30d_chassis")
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("command_timeout", 0.25)
        self.declare_parameter("max_linear_speed", 0.25)
        self.declare_parameter("max_reverse_speed", 0.45)
        self.declare_parameter("max_angular_speed", 1.8)
        self.declare_parameter("feedback_required", True)
        self.declare_parameter("feedback_timeout", 0.5)
        self.declare_parameter("linear_slew_rate", 1.2)
        self.declare_parameter("linear_deceleration", 0.9)
        self.declare_parameter("angular_slew_rate", 3.0)
        self.declare_parameter("invert_linear", True)
        self.declare_parameter("invert_angular", True)
        self.declare_parameter("steering_gain", 1.0)
        self.steering_response = tuple(self.declare_parameter(key, default).value for key, default in (
            ("steering_response_left", 1.), ("steering_response_right", 1.),
            ("steering_deadband", 0.)))
        left, right, deadband = self.steering_response
        if not (0.1 <= left <= 10. and 0.1 <= right <= 10. and 0. <= deadband <= .2):
            raise ValueError("Invalid steering response calibration")
        self.declare_parameter("steering_gain_at_max_speed", 0.85)
        self.declare_parameter("steering_gain_speed_reference", 0.45)
        self.declare_parameter("invert_linear_feedback", True)
        self.declare_parameter("minimum_turning_radius", 0.25)
        self.declare_parameter("curvature_slew_rate", 8.0)
        self.declare_parameter("max_lateral_acceleration", 0.10)
        self.declare_parameter("max_turn_speed", 0.20)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("wheel_odometry_scale", 1.0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("require_laser_odometry", False)
        self.declare_parameter("use_gyro_heading", False)
        self.declare_parameter("gyro_sign", 1.0)
        self.declare_parameter("rear_track", 0.162)
        self.declare_parameter("min_inner_wheel_speed", 0.0)
        self.declare_parameter("wheelbase", 0.144)
        self.declare_parameter("max_steering_angle", 0.6108652382)
        self.declare_parameter("reverse_steering_sign", 1.0)
        self.declare_parameter("direct_steering_angle_mode", False)
        self.port = self.get_parameter("port").value
        self.timeout = float(self.get_parameter("command_timeout").value)
        self.max_linear = float(self.get_parameter("max_linear_speed").value)
        self.max_reverse = float(self.get_parameter("max_reverse_speed").value)
        if not math.isfinite(self.max_reverse) or self.max_reverse <= 0.:
            raise ValueError("Reverse speed limit must be positive")
        self.max_angular = float(self.get_parameter("max_angular_speed").value)
        self.feedback_required = bool(self.get_parameter("feedback_required").value)
        self.feedback_timeout = float(self.get_parameter("feedback_timeout").value)
        self.linear_slew_rate = float(self.get_parameter("linear_slew_rate").value)
        self.linear_deceleration = float(self.get_parameter("linear_deceleration").value)
        if self.linear_slew_rate <= 0. or self.linear_deceleration <= 0.:
            raise ValueError("Acceleration and deceleration must be positive")
        self.angular_slew_rate = float(self.get_parameter("angular_slew_rate").value)
        self.invert_linear = bool(self.get_parameter("invert_linear").value)
        self.invert_angular = bool(self.get_parameter("invert_angular").value)
        self.steering_gain = float(self.get_parameter("steering_gain").value)
        if not math.isfinite(self.steering_gain) or self.steering_gain <= 0.:
            raise ValueError("steering_gain must be a positive finite value")
        self.steering_gain_at_max_speed = float(
            self.get_parameter("steering_gain_at_max_speed").value)
        self.steering_gain_speed_reference = float(
            self.get_parameter("steering_gain_speed_reference").value)
        if (not math.isfinite(self.steering_gain_at_max_speed)
                or self.steering_gain_at_max_speed <= 0.
                or not math.isfinite(self.steering_gain_speed_reference)
                or self.steering_gain_speed_reference <= 0.):
            raise ValueError("Invalid speed-dependent steering gain")
        self.invert_linear_feedback = bool(self.get_parameter("invert_linear_feedback").value)
        self.turn_radius = float(self.get_parameter("minimum_turning_radius").value)
        self.curvature_rate = float(self.get_parameter("curvature_slew_rate").value)
        self.lateral_acceleration = float(self.get_parameter("max_lateral_acceleration").value)
        self.turn_speed = float(self.get_parameter("max_turn_speed").value)
        if min(self.turn_radius, self.curvature_rate,
               self.lateral_acceleration, self.turn_speed) <= 0.:
            raise ValueError("Ackermann steering limits must be positive")
        self.odom_frame = self.get_parameter("odom_frame").value
        self.wheel_odometry_scale = self.get_parameter("wheel_odometry_scale").value
        if not math.isfinite(self.wheel_odometry_scale) or self.wheel_odometry_scale <= 0.:
            raise ValueError("Invalid wheel_odometry_scale")
        self.base_frame = self.get_parameter("base_frame").value
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.require_laser_odometry = bool(self.get_parameter("require_laser_odometry").value)
        self.use_gyro_heading = bool(self.get_parameter("use_gyro_heading").value)
        self.heading = HeadingFeedback(float(self.get_parameter("gyro_sign").value))
        self.rear_track = float(self.get_parameter("rear_track").value)
        self.min_inner_wheel_speed = float(self.get_parameter("min_inner_wheel_speed").value)
        self.wheelbase = float(self.get_parameter("wheelbase").value)
        self.max_steering_angle = float(
            self.get_parameter("max_steering_angle").value)
        self.reverse_steering_sign = float(
            self.get_parameter("reverse_steering_sign").value)
        if self.reverse_steering_sign not in (-1.0, 1.0):
            raise ValueError("reverse_steering_sign must be -1 or 1")
        self.direct_steering_angle_mode = bool(
            self.get_parameter("direct_steering_angle_mode").value)
        if (not math.isfinite(self.wheelbase) or self.wheelbase <= 0.
                or not math.isfinite(self.max_steering_angle)
                or not 0. < self.max_steering_angle < math.pi / 2
                or not math.isfinite(self.max_angular) or self.max_angular <= 0.):
            raise ValueError("Invalid Ackermann wheelbase or steering angle limit")
        if self.rear_track <= 0. or self.min_inner_wheel_speed < 0.:
            raise ValueError("Invalid rear wheel speed limits")
        self.last_telemetry = 0.
        self.slip_since = None
        self.last_slip_warning = 0.
        self.feedback_pub = self.create_publisher(String, "/pharmacy/chassis_feedback", 10)
        self.last_laser_odometry = None
        self.serial = None
        self.lock_file = None
        self.rx = bytearray()
        self.last_cmd = (0.0, 0.0, 0.0)
        self.output_cmd = (0.0, 0.0, 0.0)
        self.last_tx_steering_angle = 0.0
        self.last_wire_yaw = 0.0
        self.last_cmd_time = 0.0
        self.last_tx_time = 0.0
        self.last_feedback_time = None
        self.feedback_speed = 0.
        self.feedback_gyro = None
        self.curvature_gain = self.declare_parameter("curvature_feedback_gain", 0.).value
        self.direction_gate = DirectionGate()
        self.last_feedback_warning = 0.0
        self.last_software_stop = None
        self.x = self.y = self.yaw = 0.0
        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter("odom_topic").value, 20)
        self.applied_pub = self.create_publisher(Twist, "/pharmacy/chassis_cmd", 10)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        if self.require_laser_odometry:
            self.create_subscription(Odometry, "/odom", self.on_laser_odometry, 5)
        self.timer = self.create_timer(0.01, self.poll_serial)
        self.open_serial()

    def open_serial(self):
        try:
            import serial
            self.lock_file = open("/tmp/pharmacy_ros2_c30d.lock", "w")
            try:
                fcntl.flock(self.lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError(
                    "another c30d_driver_node is already running; refusing a second chassis driver"
                )
            self.serial = serial.Serial(
                self.port, int(self.get_parameter("baud").value),
                timeout=0, write_timeout=0.1, exclusive=True,
            )
            self.serial.reset_input_buffer()
            self.get_logger().info("C30D serial open: %s" % self.port)
        except Exception as exc:
            self.get_logger().error("C30D serial unavailable (%s): %s" % (self.port, exc))
            if self.lock_file is not None:
                self.lock_file.close()
                self.lock_file = None
            raise

    def on_cmd(self, msg):
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.last_cmd = (0., 0., 0.)
            return
        limited = max(-min(self.max_reverse, self.max_linear),
                      min(self.max_linear, linear))
        if getattr(self, "direct_steering_angle_mode", False):
            # Isolated lifted-chassis check: angular.z is the C30D front
            # wheel angle, not ROS body yaw rate.
            max_angle = getattr(self, "max_steering_angle", 0.6108652382)
            angle = max(-max_angle, min(max_angle, angular))
            self.last_cmd = (limited, 0.0, angle)
            self.last_cmd_time = time.monotonic()
            return
        if abs(linear) > 1e-6:
            angular *= limited/linear
        # Reduce steering demand at speed.  A fixed gain makes a fast
        # Ackermann chassis overshoot a path, then reverse the correction.
        # Keep the calibrated gain available at crawl speed for final
        # approach, but taper it toward the high-speed value.
        speed_fraction = min(
            1.0, abs(limited) / self.steering_gain_speed_reference)
        gain = (self.steering_gain
                + (self.steering_gain_at_max_speed - self.steering_gain)
                * speed_fraction)
        gyro = (self.feedback_gyro if self.last_feedback_time is not None
                and time.monotonic() - self.last_feedback_time < .15 else None)
        angular = curvature_feedback(limited, angular * gain, self.feedback_speed * self.wheel_odometry_scale,
                                     gyro, self.curvature_gain)
        angular = compensate_steering(limited, angular, self.wheelbase, *self.steering_response)
        self.last_cmd = (
            limited,
            0.0,
            max(-self.max_angular, min(self.max_angular, angular)),
        )
        self.last_cmd_time = time.monotonic()

    def on_laser_odometry(self, msg):
        import math
        age = (self.get_clock().now().nanoseconds / 1e9
               - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9)
        p = msg.pose.pose.position
        if (-0.1 <= age < 0.5 and
                all(math.isfinite(v) for v in (p.x, p.y,
                    msg.twist.twist.linear.x, msg.twist.twist.angular.z))):
            self.last_laser_odometry = time.monotonic()

    def poll_serial(self):
        now = time.monotonic()
        if self.serial is None or not self.serial.is_open:
            return
        cmd = self.last_cmd
        if now - self.last_cmd_time > self.timeout:
            cmd = (0.0, 0.0, 0.0)
        if self.use_gyro_heading and not self.heading.ready:
            cmd = (0.0, 0.0, 0.0)
        if self.require_laser_odometry and (
            self.last_laser_odometry is None or now - self.last_laser_odometry > 0.6
        ):
            cmd = (0.0, 0.0, 0.0)
        # Never pass motion through until the selected device proves it is a
        # live C30D by returning a valid feedback frame.
        if self.feedback_required and (
            self.last_feedback_time is None
            or now - self.last_feedback_time > self.feedback_timeout
        ):
            cmd = (0.0, 0.0, 0.0)
            if now - self.last_feedback_warning >= 2.0:
                self.get_logger().warning(
                    "No valid C30D feedback; holding zero output on %s" % self.port
                )
                self.last_feedback_warning = now
        if now - self.last_tx_time >= 0.05:
            dt = min(0.1, now - self.last_tx_time) if self.last_tx_time else 0.05
            if getattr(self, "direct_steering_angle_mode", False):
                next_v = self._approach(
                    self.output_cmd[0], cmd[0],
                    (self.linear_deceleration if abs(cmd[0]) < abs(self.output_cmd[0])
                     else self.linear_slew_rate) * dt)
                next_angle = self._approach(
                    self.output_cmd[2], cmd[2],
                    self.angular_slew_rate * dt)
                self.output_cmd = (next_v, 0.0, next_angle)
            else:
                cmd = self.direction_gate.allow(
                    cmd, now, self.last_feedback_time, self.feedback_speed, self.feedback_timeout)
                # 先确认能否换向，再按底盘的加减速和曲率变化限制生成这一帧的指令。
                self.output_cmd = limit_command(
                    self.output_cmd, cmd, dt, self.turn_radius,
                    self.linear_slew_rate, self.curvature_rate,
                    self.lateral_acceleration, self.turn_speed,
                    self.rear_track, self.min_inner_wheel_speed,
                    self.linear_deceleration,
                )
            try:
                tx_linear = -self.output_cmd[0] if self.invert_linear else self.output_cmd[0]
                yaw_rate = limited_wire_yaw(
                    self.output_cmd[0], self.output_cmd[2], self.wheelbase,
                    self.max_steering_angle, self.max_angular,
                    self.direct_steering_angle_mode, self.reverse_steering_sign)
                tx_angular = -yaw_rate if self.invert_angular else yaw_rate
                frame = command_frame(tx_linear, 0.0, tx_angular)
                self.serial.write(frame)
                self.last_wire_yaw = int.from_bytes(frame[7:9], "big", signed=True) / 1000.
                self.last_tx_steering_angle = steering_angle_for_yaw_rate(
                    self.output_cmd[0], yaw_rate, self.wheelbase, self.reverse_steering_sign)
                self.direction_gate.sent(self.output_cmd[0], now)
                applied = Twist()
                applied.linear.x, applied.angular.z = self.output_cmd[0], yaw_rate
                self.applied_pub.publish(applied)
                self.last_tx_time = now
            except Exception as exc:
                self.get_logger().error("C30D serial write failed: %s" % exc)
                self.last_cmd = (0.0, 0.0, 0.0)
                return
        try:
            count = self.serial.in_waiting
            if count:
                self.rx.extend(self.serial.read(min(count, 256)))
        except Exception as exc:
            self.get_logger().error("C30D serial read failed: %s" % exc)
            return
        self.consume_feedback(now)

    @staticmethod
    def _approach(current, target, step):
        if target > current:
            return min(target, current + step)
        return max(target, current - step)

    def consume_feedback(self, now):
        while True:
            try:
                start = self.rx.index(HEADER)
            except ValueError:
                self.rx.clear()
                return
            if start:
                del self.rx[:start]
            if len(self.rx) < FEEDBACK_SIZE:
                return
            candidate = bytes(self.rx[:FEEDBACK_SIZE])
            decoded = parse_feedback(candidate)
            if decoded is None:
                del self.rx[0]
                continue
            del self.rx[:FEEDBACK_SIZE]
            self.publish_odom(decoded, now)

    def publish_odom(self, data, now):
        # This vehicle reports encoder velocity with the opposite forward axis.
        linear_x = -data["linear_x"] if self.invert_linear_feedback else data["linear_x"]
        self.feedback_speed = linear_x
        encoder_w = data["angular_z"]
        was_ready = self.heading.ready
        gyro_w = self.heading.update(
            data["gyro_z"], linear_x, encoder_w,
            self.output_cmd[0], self.output_cmd[2], now)
        self.feedback_gyro = gyro_w if self.use_gyro_heading else None
        if self.heading.ready and not was_ready:
            self.get_logger().info(
                "Gyro bias calibrated: %.6f rad/s; heading source=%s"
                % (self.heading.bias, "gyro" if self.use_gyro_heading else "encoders"))
        angular_z = (gyro_w if gyro_w is not None else 0.) if self.use_gyro_heading else encoder_w
        disagreement = gyro_w is not None and abs(encoder_w - gyro_w) > .25
        if not disagreement:
            self.slip_since = None
        elif self.slip_since is None:
            self.slip_since = now
        slip = self.slip_since is not None and now - self.slip_since > .3
        if slip and now - self.last_slip_warning > 2.:
            self.get_logger().warning(
                "Encoder/gyro yaw disagreement: encoder=%.3f gyro=%.3f rad/s; "
                "check wheel slip, steering calibration and feedback axes"
                % (encoder_w, gyro_w))
            self.last_slip_warning = now
        if now - self.last_telemetry >= .1:
            message = String()
            message.data = json.dumps({
                "encoder_v": linear_x, "encoder_w": encoder_w,
                "gyro_raw_w": data["gyro_z"], "gyro_w": gyro_w,
                "gyro_bias": self.heading.bias, "gyro_ready": self.heading.ready,
                "heading_source": "gyro" if self.use_gyro_heading else "encoders",
                "yaw_disagreement": slip, "voltage": data["voltage"],
                "command_v": self.output_cmd[0], "command_w": self.output_cmd[2],
                "requested_steering_angle": (
                    self.last_cmd[2] if getattr(
                        self, "direct_steering_angle_mode", False)
                    else steering_angle_for_yaw_rate(
                        self.last_cmd[0], self.last_cmd[2],
                        getattr(self, "wheelbase", 0.144),
                        getattr(self, "reverse_steering_sign", 1.0))),
                "tx_steering_angle": self.last_tx_steering_angle,
                "wire_yaw_rad_s": self.last_wire_yaw,
                "steering_mode": (
                    "direct_angle" if getattr(
                        self, "direct_steering_angle_mode", False)
                    else "yaw_rate"),
            }, allow_nan=False)
            self.feedback_pub.publish(message)
            self.last_telemetry = now
        if data["software_stop"] != self.last_software_stop:
            self.get_logger().warning(
                "C30D feedback: software_stop=%d voltage=%.2fV"
                % (data["software_stop"], data["voltage"])
            )
            self.last_software_stop = data["software_stop"]
        stamp = self.get_clock().now().to_msg()
        odom_speed = linear_x * self.wheel_odometry_scale
        if self.last_feedback_time is not None:
            dt = now - self.last_feedback_time
            if 0.0 < dt < 0.25:
                mid_yaw = self.yaw + angular_z * dt * 0.5
                self.x += odom_speed * dt * math.cos(mid_yaw)
                self.y += odom_speed * dt * math.sin(mid_yaw)
                self.yaw += angular_z * dt
        self.last_feedback_time = now
        half = self.yaw * 0.5
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(half)
        odom.pose.pose.orientation.w = math.cos(half)
        odom.twist.twist.linear.x = odom_speed
        odom.twist.twist.angular.z = angular_z
        odom.pose.covariance[0] = 0.5 if slip else 0.05
        odom.pose.covariance[7] = 0.5 if slip else 0.05
        odom.pose.covariance[35] = 0.1
        odom.twist.covariance[0] = 0.2 if slip else 0.02
        odom.twist.covariance[35] = 0.01 if self.use_gyro_heading and self.heading.ready else 0.05
        self.odom_pub.publish(odom)
        if self.tf_pub:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf_pub.sendTransform(transform)

    def destroy_node(self):
        try:
            if self.serial and self.serial.is_open:
                self.serial.write(command_frame(0.0, 0.0, 0.0))
                self.serial.close()
            if self.lock_file is not None:
                fcntl.flock(self.lock_file.fileno(), fcntl.LOCK_UN)
                self.lock_file.close()
                self.lock_file = None
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = C30DDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as exc:
        if not isinstance(exc, KeyboardInterrupt):
            print("C30D driver stopped: %s" % exc)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
