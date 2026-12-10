"""Track the initial straight segment; subsequent legs use Nav2."""
import math


def verify_station_pose(pose, target, xy_tolerance, yaw_tolerance):
    # 车可能已经越过停车线却仍偏在一侧，验收时要算地图上的直线距离，并检查车头朝向。
    distance = math.hypot(pose[0] - target[0], pose[1] - target[1])
    heading = abs(math.remainder(pose[2] - target[2], 2 * math.pi))
    if not (distance <= xy_tolerance and heading <= yaw_tolerance):
        raise ValueError("position_error_cm=%.2f yaw_error_deg=%.2f" %
                         (100 * distance, math.degrees(heading)))
    return distance, heading


class StraightApproach:
    def __init__(self, pose, target, max_speed=.18, deceleration=.9, response_time=.55):
        if (not all(math.isfinite(v) for v in (max_speed, deceleration, response_time))
                or max_speed <= 0. or deceleration <= 0. or response_time < 0.):
            raise ValueError("Straight approach limits must be positive")
        self.max_speed, self.deceleration = max_speed, deceleration
        self.response_time = response_time
        self.target = target
        self.x, self.y, self.yaw = pose
        self.dx, self.dy = math.cos(self.yaw), math.sin(self.yaw)
        tx, ty = target[:2]
        self.distance = (tx-self.x)*self.dx + (ty-self.y)*self.dy
        lateral = -(tx-self.x)*self.dy + (ty-self.y)*self.dx
        if self.distance < .05 or self.distance > 1.5 or abs(lateral) > .12:
            raise ValueError("QR1 is not straight ahead; check START position and heading")
        self.yaw = math.atan2(ty-self.y, tx-self.x)
        self.dx, self.dy = math.cos(self.yaw), math.sin(self.yaw)
        self.distance = math.hypot(tx-self.x, ty-self.y)
        self.stopping = False
        self.last_update = None
        self.trim = 0.
        self.diagnostics = {}

    def speed(self, pose, measured_speed=0.):
        x, y, yaw = pose
        travelled = (x-self.x)*self.dx + (y-self.y)*self.dy
        lateral = -(x-self.x)*self.dy + (y-self.y)*self.dx
        heading = math.atan2(math.sin(yaw-self.yaw), math.cos(yaw-self.yaw))
        if abs(lateral) > .15 or abs(heading) > .35:
            raise ValueError("Initial straight approach exceeded tracking limits; stopped")
        remaining = self.distance-travelled
        # 进入停车段后持续给零速，最终到达判定交给任务节点检查停稳后的地图位姿。
        stopping_distance = (measured_speed * self.response_time
                             + measured_speed ** 2 / (2 * self.deceleration))
        if remaining <= max(.025, stopping_distance):
            self.stopping = True
        if self.stopping:
            return 0.
        # Leave room for braking rather than carrying cruise speed to the point.
        # Solve remaining = speed*response_time + speed^2/(2*deceleration).
        lag = self.deceleration*self.response_time
        brake_cap = math.sqrt(lag*lag+2*self.deceleration*remaining)-lag
        return min(self.max_speed, max(.03, 1.8*remaining), brake_cap)

    def command(self, pose, now, yaw_rate=0., measured_speed=0.):
        if not all(math.isfinite(v) for v in (*pose, now, yaw_rate, measured_speed)):
            raise ValueError("Invalid straight tracking feedback")
        speed = self.speed(pose, abs(measured_speed))
        lateral = -(pose[0]-self.x)*self.dy + (pose[1]-self.y)*self.dx
        heading = math.atan2(math.sin(pose[2]-self.yaw), math.cos(pose[2]-self.yaw))
        dt = min(.1, max(0., now-self.last_update)) if self.last_update is not None else 0.
        self.last_update = now
        # Predict a short response interval to release correction before overshoot.
        error = -1.5*(heading+.25*yaw_rate)-.6*math.atan2(lateral, .3)
        candidate = max(-.12, min(.12, self.trim-.5*heading*dt))
        limit = min(.22, speed*1.8)
        if abs(error+candidate) <= limit:
            self.trim = candidate
        angular = max(-limit, min(limit, error+self.trim)) if speed > 0. else 0.
        self.diagnostics = {
            "lateral_error": lateral, "heading_error": heading,
            "yaw_rate": yaw_rate, "trim": self.trim,
            "command_v": speed, "command_w": angular,
        }
        return speed, angular
