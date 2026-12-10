"""Ackermann simulation with an optional empirically fitted steering response."""
# 用阿克曼运动学推演位姿，以便离线测试导航指令、响应延迟和任务流程。
import math
import json
from collections import deque

from .ackermann_control import DirectionGate, compensate_steering, curvature_feedback, limit_command


class LocalizationResponse:
    """Predict localization from encoder increments and simulated position fixes."""

    def __init__(self, start, config_dir):
        profile = json.loads((config_dir / "r3plus_simulation.json").read_text(encoding="utf8"))
        self.position_tau = float(profile["localization_xy_time_constant_s"])
        self.position_gain = float(profile.get("localization_xy_gain", 1.))
        self.heading_tau = float(profile["localization_heading_time_constant_s"])
        self.heading_fraction = float(profile["localization_heading_lag_fraction"])
        self.tf_lead = float(profile["localization_tf_lead_s"])
        if (not all(math.isfinite(v) and v > 0 for v in (self.position_tau, self.heading_tau))
                or not .2 <= self.position_gain <= 1.5
                or not 0 <= self.heading_fraction <= 1 or not 0 <= self.tf_lead < 1):
            raise ValueError("Invalid localization response profile")
        self.x, self.y, self.yaw = start
        self.c, self.s = math.cos(self.yaw), math.sin(self.yaw)
        self.correct_x = self.correct_y = self.filtered_heading = self.scan_elapsed = 0.

    def update(self, encoder_pose, ground_xy, dt, scan):
        ox, oy, heading = encoder_pose
        x = self.x + self.c*ox - self.s*oy
        y = self.y + self.s*ox + self.c*oy
        self.scan_elapsed += dt
        if scan:
            alpha = -math.expm1(-self.scan_elapsed/self.position_tau)
            self.correct_x += alpha*(self.position_gain*(ground_xy[0]-x)-self.correct_x)
            self.correct_y += alpha*(self.position_gain*(ground_xy[1]-y)-self.correct_y)
            self.scan_elapsed = 0.
        self.filtered_heading += -math.expm1(-dt/self.heading_tau)*(heading-self.filtered_heading)
        yaw = self.yaw + heading + self.heading_fraction*(self.filtered_heading-heading)
        return x+self.correct_x, y+self.correct_y, yaw


class AckermannPlant:
    @classmethod
    def for_navigation(cls, vehicle, pose, config_dir, profile_path=None):
        path = profile_path if profile_path is not None else config_dir / "r3plus_simulation.json"
        fitted = json.loads(path.read_text(encoding="utf-8"))["profile"]
        required = {"sim_steering_delay", "sim_steering_time_constant", "sim_ground_speed_scale",
                    "sim_left_curvature_scale", "sim_right_curvature_scale", "sim_ground_curvature_limit"}
        optional = {"sim_steering_deadband", "sim_steering_return_time_constant", "sim_lateral_lag_arm_m",
                    "sim_left_curvature_limit", "sim_curvature_bias", "sim_driver_period_s",
                    "sim_slow_forward_left_gain"}
        if not isinstance(fitted, dict) or not required <= fitted.keys() <= required | optional:
            raise ValueError(f"Invalid steering profile keys in {path}")
        for key, value in fitted.items():
            if key == "sim_curvature_bias":
                if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > .25:
                    raise ValueError(f"Invalid {key} in {path}")
                continue
            zero_allowed = key in ("sim_steering_delay", "sim_steering_deadband", "sim_lateral_lag_arm_m")
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0 or (value == 0 and not zero_allowed):
                raise ValueError(f"Invalid {key} in {path}")
        return cls({**vehicle, **fitted}, pose)

    def __init__(self, vehicle, pose, curvature_rate=None):
        self.vehicle = vehicle
        self.wheel_model = "sim_steering_delay" in vehicle
        if self.wheel_model:
            self.wheelbase = float(vehicle["wheelbase"])
            if self.wheelbase <= 0. or vehicle["sim_steering_delay"] < 0. or vehicle["sim_steering_time_constant"] <= 0.:
                raise ValueError("Invalid steering simulation parameters")
        self.curvature_rate = (float(vehicle.get("curvature_slew_rate", 4.))
                               if curvature_rate is None else curvature_rate)
        self.reset(pose)

    def reset(self, pose):
        self.x, self.y, self.yaw = map(float, pose)
        self.speed = self.curvature = self.omega = 0.0
        self.encoder_speed = 0.
        self.wheel_angle = 0.
        self.distance = 0.0
        self.command = (0., 0., 0.)
        self.time = 0.
        self.next_tx = self.last_tx = 0.
        self.direction_gate = DirectionGate()
        self.history = deque([(0., 0., 0.)])
        self.wire_history = deque([(-1., 0.)])

    def step(self, linear, angular, dt):
        v = self.vehicle
        period = v.get("sim_driver_period_s", 0.)
        if period and self.time+1e-9 < self.next_tx:
            self.step_applied(self.command[0],self.command[2],dt)
            return
        tx_dt = (self.time-self.last_tx or period) if period else dt
        self.last_tx = self.time
        self.next_tx += period
        limited = max(-min(v["max_speed"], v.get("max_reverse_speed", v["max_speed"])),
                      min(v["max_speed"], linear))
        if abs(linear) > 1e-6:
            angular *= limited/linear
        linear = limited
        fraction = min(1., abs(linear) / v.get("steering_gain_speed_reference", .45))
        gain = v.get("steering_gain", 1.)
        gain += fraction * (v.get("steering_gain_at_max_speed", gain) - gain)
        angular = curvature_feedback(linear, angular * gain, self.encoder_speed * v.get("wheel_odometry_scale", 1.),
                                     self.omega if self.wheel_model and v.get("use_gyro_heading") else None,
                                     v.get("curvature_feedback_gain", 0.))
        angular = compensate_steering(linear, angular, v.get("wheelbase", .144),
                                      v.get("steering_response_left", 1.),
                                      v.get("steering_response_right", 1.),
                                      v.get("steering_deadband", 0.))
        angular = max(-v["max_angular_speed"], min(v["max_angular_speed"], angular))
        # Exercise the same coupled limiter as the physical serial driver,
        # including the inner-wheel constraint at low approach speeds.
        target = self.direction_gate.allow(
            (linear, 0., angular), self.time, self.time, self.encoder_speed, dt)
        self.command = limit_command(
            self.command, target, min(.1,tx_dt),
            v["minimum_turning_radius"], v["linear_acceleration"],
            self.curvature_rate, v.get("max_lateral_acceleration", .10),
            v.get("max_turn_speed", .20), v.get("rear_track", .162),
            v.get("min_inner_wheel_speed", 0.),
            v.get("linear_deceleration", v["linear_acceleration"]),
        )
        self.direction_gate.sent(self.command[0], self.time)
        self.step_applied(self.command[0], self.command[2], dt)

    def step_applied(self, speed, yaw_rate, dt):
        """Bench replay starts after the driver's limiter; never limit this input a second time."""
        v = self.vehicle
        self.command = (speed, 0., yaw_rate)
        self.time += dt
        previous_omega = self.omega
        if self.wheel_model:
            wire_limit = min(v["max_angular_speed"],
                             abs(speed)*math.tan(v["max_steering_angle"])/self.wheelbase)
            wire = max(-wire_limit, min(wire_limit, yaw_rate))
            self.wire_history.append((self.time, wire))
            while len(self.wire_history)>1 and self.wire_history[1][0]<=self.time-.20+1e-9:
                self.wire_history.popleft()
        steering = self.command[2]
        if self.wheel_model:
            # 底盘限幅后的等效轮角随舵机响应变化，车身转速由同一时刻的车速与轮角决定。
            steering = (math.atan(self.wheelbase * steering / self.command[0])
                        if abs(self.command[0]) > 1e-6 else 0.)
            bound = v["max_steering_angle"]
            steering = max(-bound, min(bound, steering))
        self.history.append((self.time, self.command[0], steering))
        delays = [float(v.get(name+"_response_delay", 0.)) for name in ("linear", "angular")]
        if self.wheel_model:
            delays[1] = v["sim_steering_delay"]
        while len(self.history) > 2 and self.history[1][0] <= self.time-max(delays):
            self.history.popleft()
        values = []
        for index, name, previous, delay in (
            (1, "linear", self.encoder_speed, delays[0]),
            (2, "angular", self.wheel_angle if self.wheel_model else self.omega, delays[1]),
        ):
            target = 0.
            stopped_command = False
            for stamp, speed, omega in self.history:
                if stamp > self.time-delay+1e-9:
                    break
                target = speed if index == 1 else omega
                stopped_command = abs(speed) < 1e-6
            tau = float(v.get(name+"_response_time_constant", 0.))
            if self.wheel_model and index == 2:
                tau = v["sim_steering_time_constant"]
                if previous * (target-previous) < 0. and not stopped_command:
                    tau = v.get("sim_steering_return_time_constant", tau)
            alpha = 1.-math.exp(-dt/tau) if tau > 0. else 1.
            values.append(previous+alpha*(target-previous))
        self.encoder_speed, self.omega = values
        self.speed = self.encoder_speed * v.get("sim_ground_speed_scale", 1.)
        if self.wheel_model:
            self.wheel_angle = values[1]
            effective_angle = math.copysign(
                max(0., abs(self.wheel_angle)-v.get("sim_steering_deadband", 0.)), self.wheel_angle)
            gain = v.get("sim_left_curvature_scale" if self.wheel_angle >= 0.
                         else "sim_right_curvature_scale", 1.)
            curvature = gain * math.tan(effective_angle) / self.wheelbase
            limit = v.get("sim_ground_curvature_limit", math.inf)
            curvature += v.get("sim_curvature_bias", 0.)
            curvature = max(-limit, min(v.get("sim_left_curvature_limit", limit), curvature))
            # 低速前进左转的实测曲率较大，在两档采样车速之间平滑过渡。
            if self.speed > 0. and curvature > 0. and effective_angle > 0.:
                slow_fraction = max(0., min(1., (.30 - self.speed) / .15))
                curvature *= 1. + slow_fraction * (v.get("sim_slow_forward_left_gain", 1.) - 1.)
            self.omega = self.speed * curvature
        else:
            physical_limit = abs(self.speed)/v["minimum_turning_radius"]
            self.omega = max(-physical_limit, min(physical_limit, self.omega))
        if abs(self.speed) < 1e-6:
            self.speed = self.omega = 0.
        elif self.wheel_model and self.speed>.02 and self.command[0]>=0.:
            target = .905*self.wire_history[0][1]
            self.omega = previous_omega + (-math.expm1(-dt/.33))*(target-previous_omega)
        self.curvature = self.omega/self.speed if abs(self.speed) > 1e-6 else 0.
        mid = self.yaw + self.omega * dt / 2
        # 雷达配准测到的车体横向速度只作用于地面轨迹，不混入编码器反馈。
        side = -v.get("sim_lateral_lag_arm_m", 0.) * self.omega
        self.x += (self.speed * math.cos(mid) - side * math.sin(mid)) * dt
        self.y += (self.speed * math.sin(mid) + side * math.cos(mid)) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.omega * dt),
                              math.cos(self.yaw + self.omega * dt))
        self.distance += math.hypot(self.speed, side) * dt

