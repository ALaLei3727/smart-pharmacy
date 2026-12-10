"""Timed low-speed keyboard commands, independent of ROS and the terminal."""
# 将键盘输入换成短时有效的运动指令，持续时间决定单次按键的移动量。
import time

MIN_TURN_RADIUS = 0.35
KEYBOARD_TURN_RADIUS = 0.60


class HeldKeysCommand:
    """Full key snapshots with a deadline for lost remote input."""

    def __init__(self, clock=time.monotonic, timeout=0.25):
        self.clock = clock
        self.timeout = timeout
        self.deadline = 0.0
        self.keys = set()

    def update(self, keys):
        if not isinstance(keys, str) or any(key not in "wasdx " for key in keys):
            raise ValueError("Invalid keyboard snapshot")
        self.keys = set(keys)
        self.deadline = self.clock() + self.timeout

    def velocity(self):
        if self.clock() >= self.deadline or self.keys.intersection("x "):
            return (0.0, 0.0)
        forward = int("w" in self.keys) - int("s" in self.keys)
        steering = int("a" in self.keys) - int("d" in self.keys)
        speed = 0.20 if forward > 0 else 0.17
        linear = forward * speed
        # ROS positive yaw is left; the driver handles the hardware inversion.
        # Reverse yaw flips to keep the front wheels pointed the same way.
        # Use a wider keyboard turn than the firmware's minimum radius.
        # This reduces steering demand and the inner wheel's speed reduction.
        return (linear, linear * steering / KEYBOARD_TURN_RADIUS)


class JogCommand:
    def __init__(self, duration=0.25, clock=time.monotonic):
        self.clock = clock
        self.duration = duration
        self.deadline = 0.0
        self.command = (0.0, 0.0)
        self.direction = 1

    def key(self, value):
        if value not in ("w", "s", "a", "d", " ", "x"):
            return False
        command_duration = self.duration
        if value == "w":
            self.direction = 1
            self.command = (0.20, 0.0)
        elif value == "s":
            self.direction = -1
            self.command = (-0.17, 0.0)
        elif value in ("a", "d"):
            # The serial protocol expects yaw rate; C30D converts it to a
            # steering angle and enforces its 0.35 m minimum radius.
            turn_speed = 0.20 if self.direction > 0 else 0.17
            turn_sign = 1 if value == "a" else -1
            self.command = (
                self.direction*turn_speed,
                self.direction*turn_sign*turn_speed/MIN_TURN_RADIUS,
            )
            command_duration = 1.0
        else:
            self.direction = 1
            self.command = (0.0, 0.0)
        self.deadline = self.clock() + command_duration
        return True

    def velocity(self):
        if self.clock() >= self.deadline:
            self.command = (0.0, 0.0)
        return self.command
