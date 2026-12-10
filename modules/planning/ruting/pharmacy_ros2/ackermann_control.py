"""Couple speed and yaw commands so the requested steering stays achievable."""
import math


class DirectionGate:
    def __init__(self):
        self.direction = 0
        self.zero_since = None

    def sent(self, velocity, now):
        if velocity:
            self.direction = 1 if velocity > 0 else -1
            self.zero_since = None
        elif self.zero_since is None:
            self.zero_since = now

    def allow(self, target, now, feedback_time, measured_speed, timeout):
        # 反向命令只接受下发零速之后的新反馈，避免把上一段起步前的静止读数当成这次刹停。
        if self.direction * target[0] >= 0:
            return target
        if (self.zero_since is not None and feedback_time is not None
                and self.zero_since < feedback_time <= now
                and now - feedback_time <= timeout and abs(measured_speed) < .02):
            return target
        return (0., 0., 0.)


def curvature_feedback(linear, angular, ground_speed, gyro_rate, gain):
    # 倒车时用带符号车速还原曲率。起步、换向和陀螺仪缺帧时只用前馈。
    if (not gain or gyro_rate is None or not math.isfinite(gyro_rate)
            or not math.isfinite(ground_speed) or abs(ground_speed) < .07
            or abs(linear) < .01 or linear * ground_speed <= 0.):
        return angular
    error = angular / linear - gyro_rate / ground_speed
    return angular + linear * max(-1., min(1., gain * error))


def compensate_steering(linear, angular, wheelbase, left_gain, right_gain, deadband):
    if abs(linear) < 1e-6 or abs(angular) < 1e-6:
        return 0.
    curvature = angular / linear
    response = left_gain if curvature > 0. else right_gain
    angle = math.atan(wheelbase * curvature / response)
    # 逐步补偿中位死区，避免小修正经过零点时跳变。
    angle += math.copysign(deadband * min(1., abs(curvature)), curvature)
    return linear * math.tan(angle) / wheelbase


def steering_angle_for_yaw_rate(linear, angular, wheelbase,
                                reverse_steering_sign=1.0):
    """Convert body yaw rate to the calibrated C30D steering-angle convention."""
    if abs(linear) <= 1e-6:
        return 0.0
    angle = math.atan(wheelbase * angular / linear)
    # angular 是车身偏航角速度（弧度/秒），angle 是下发到前轮的等效转向角（弧度）。
    if linear < 0.0:
        angle *= reverse_steering_sign
    return angle


def limit_command(previous, target, dt, radius, acceleration, curvature_rate,
                  lateral_acceleration, turn_speed, rear_track=0.,
                  min_inner_wheel_speed=0., deceleration=None):
    old_v, _, old_w = previous
    v, _, w = target
    old_curvature = old_w/old_v if abs(old_v) > 1e-6 else 0.
    curvature = max(-1/radius, min(1/radius, w/v)) if abs(v) > 1e-6 else old_curvature
    if abs(curvature) > 1e-6:
        cap = math.sqrt(lateral_acceleration/abs(curvature))
        if abs(curvature) >= 1.25:
            cap = min(cap, turn_speed)
        v = math.copysign(min(abs(v), cap), v)
    if old_v*v < 0.:
        # 刹停过程中沿原来的弯减速，避免仍向前滑行时提前打入倒车段的转角。
        v = 0.
        curvature = old_curvature
    rate = (deceleration if deceleration is not None and abs(v) < abs(old_v)
            else acceleration)
    v = old_v + max(-rate*dt, min(rate*dt, v-old_v))
    if abs(v) < 1e-6:
        return (0., 0., 0.)
    curvature = old_curvature + max(
        -curvature_rate*dt, min(curvature_rate*dt, curvature-old_curvature))
    if abs(v) > abs(old_v) and abs(curvature) > 1e-6:
        v = math.copysign(min(abs(v), math.sqrt(
            lateral_acceleration/abs(curvature))), v)
    # Reduce steering demand while decelerating into a bend; do not introduce
    # an abrupt speed step merely to satisfy the lateral acceleration limit.
    limit = min(1/radius, lateral_acceleration/(v*v))
    if rear_track > 0. and min_inner_wheel_speed > 0.:
        # Widen a creeping turn instead of commanding an almost stopped inner
        # rear wheel. Never increase the requested vehicle speed to do this.
        wheel_limit = 2.*max(0., 1.-min_inner_wheel_speed/abs(v))/rear_track
        # Retain the curvature slew bound while the vehicle decelerates.
        limit = min(limit, max(wheel_limit,
                              abs(old_curvature)-curvature_rate*dt))
    curvature = max(-limit, min(limit, curvature))
    return (v, 0., v*curvature)
