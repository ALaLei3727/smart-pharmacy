"""Single browser keyboard session with expiring, ordered key snapshots."""

from threading import Lock
import time


NAV_TOPIC = "/pharmacy/dreamview/nav_cmd_vel"
CHASSIS_TOPIC = "/pharmacy/dreamview/chassis_cmd_vel"
MOTION_TIMEOUT = .35
SESSION_TIMEOUT = 1.5


class KeyboardSession:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = Lock()
        self.available = False
        self.token = None
        self.deadline = 0.0
        self.motion_deadline = 0.0
        self.sequence = -1
        self.keys = ""
        self.paused = False

    def _release(self):
        self.token, self.keys = None, ""
        self.paused = False

    def _expire(self, now):
        if not self.token:
            return
        if now >= self.deadline:
            self._release()
        elif self.keys and now >= self.motion_deadline:
            # Require a fresh release before accepting motion after a gap.
            self.keys = ""
            self.paused = True

    def set_available(self, available):
        with self.lock:
            self.available = available
            if not available:
                self._release()
            self._expire(self.clock())
            return self.token is not None, self.keys, self.paused

    def active(self):
        with self.lock:
            self._expire(self.clock())
            return self.token is not None

    def has_motion_keys(self):
        with self.lock:
            self._expire(self.clock())
            return ("w" in self.keys) != ("s" in self.keys) and not any(
                key in self.keys for key in "x ")

    def suspend_if_idle(self):
        with self.lock:
            self._expire(self.clock())
            if self.token:
                return False
            self.available = False
            return True

    def accept(self, data):
        token, sequence = data.get("token"), data.get("sequence")
        action, keys = data.get("action"), data.get("keys", "")
        if (not isinstance(token, str) or len(token) != 36
                or type(sequence) is not int or sequence < 0
                or not isinstance(keys, str) or len(keys) > 6
                or any(key not in "wasdx " for key in keys)
                or action not in ("enable", "keys", "disable")):
            raise ValueError("Invalid keyboard packet")
        with self.lock:
            now = self.clock()
            self._expire(now)
            if action == "enable":
                if not self.available or self.token or sequence != 0 or keys:
                    return False
                self.token = token
                self.sequence = -1
            if self.token != token:
                return False
            if sequence <= self.sequence:
                return True
            if action == "disable":
                self._release()
                return True
            if not keys:
                self.paused = False
            self.keys = "" if self.paused else keys
            self.sequence = sequence
            self.motion_deadline = now + MOTION_TIMEOUT
            self.deadline = now + SESSION_TIMEOUT
            return True
