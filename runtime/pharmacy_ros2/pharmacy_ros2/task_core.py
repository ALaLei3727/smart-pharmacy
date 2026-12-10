"""Hardware-independent pharmacy task state machine."""
from dataclasses import dataclass
import math

VALID_SAMPLES = frozenset(("A", "B", "C", "AB", "AC", "BC", "ABC"))


@dataclass(frozen=True)
class Task:
    samples: str
    lab: int

    @classmethod
    def parse(cls, message):
        samples, lab = message.get("samples"), message.get("lab")
        if samples not in VALID_SAMPLES or type(lab) is not int or lab not in range(1, 5):
            raise ValueError("QR task requires valid samples and laboratory 1..4")
        return cls(samples, lab)


class Mission:
    def __init__(self, laps=3, sample_goal=0, qr2_timeout=5.0, pickup_order="CAB",
                 qr1_timeout=5.0):
        if type(laps) is not int or laps < 0 or type(sample_goal) is not int or sample_goal < 0:
            raise ValueError("laps/sample_goal must be nonnegative integers")
        if not laps and not sample_goal:
            raise ValueError("Specify a lap limit or sample goal")
        if sorted(pickup_order) != list("ABC") or any(
            not math.isfinite(v) or v <= 0 for v in (qr1_timeout, qr2_timeout)
        ):
            raise ValueError("Invalid mission settings")
        self.laps, self.sample_goal, self.qr2_timeout = laps, sample_goal, qr2_timeout
        self.pickup_order = pickup_order
        self.state, self.target, self.task = "IDLE", None, None
        self.remaining, self.completed_laps = [], 0
        self.delivered_samples, self.deadline = 0, None
        self.error, self.position = "", "START"
        self.qr1_timeout = qr1_timeout
        self.returning = False
        self.lab_wait = 0

    def go(self, target):
        self.target, self.state = target, "MOVING"
        return target

    def start(self):
        if self.state != "IDLE":
            raise ValueError("Mission is already started")
        return self.go("QR1")

    def arrive(self, target, now):
        if self.state != "MOVING" or target != self.target:
            return None
        self.position, self.target = target, None
        if target == "QR1":
            if self.returning:
                # 交付样本后回到 QR1 才记为一圈，从 START 首次到 QR1 只开启识别。
                self.completed_laps += 1
                self.returning = False
                done = (self.delivered_samples >= self.sample_goal if self.sample_goal
                        else self.completed_laps >= self.laps)
                if done:
                    self.state = "DONE"
                    return None
            self.task, self.state = None, "QR1"
            self.deadline = now + self.qr1_timeout
        elif target in "ABC":
            if not self.task:
                raise RuntimeError("Sample arrival without a QR task")
            return self.go(self.remaining.pop(0) if self.remaining else "QR2")
        elif target == "QR2":
            self.state, self.deadline = "QR2", now + self.qr2_timeout
            self.lab_wait = 0
        elif target.startswith("LAB"):
            self.delivered_samples += len(self.task.samples)
            self.returning = True
            return self.go("QR1")
        return None

    def accept_task(self, task):
        if self.state != "QR1":
            return None
        self.task = Task.parse({"samples": task.samples, "lab": task.lab})
        return None

    def accept_wait(self, seconds, now):
        if self.state != "QR2" or type(seconds) is not int or seconds not in (0, 5, 6, 7, 8, 9, 10):
            return None
        # Recognition always occupies its full window. Busy waiting starts
        # after that window, and repeated OCR messages must not extend it.
        self.lab_wait = seconds
        return None

    def tick(self, now):
        if self.state == "QR1" and now >= self.deadline:
            self.task = self.task or Task("ABC", 3)
            # 二维码决定要取哪些样本和送往哪个化验区，pickup_order 决定这些窗口的访问顺序。
            self.remaining = [point for point in self.pickup_order if point in self.task.samples]
            return self.go(self.remaining.pop(0))
        if self.state == "QR2" and now >= self.deadline:
            if self.lab_wait:
                self.state, self.deadline = "BUSY_WAIT", now + self.lab_wait
                return None
            return self.go("LAB" + str(self.task.lab))
        if self.state == "BUSY_WAIT" and now >= self.deadline:
            return self.go("LAB" + str(self.task.lab))
        return None

    def fail(self, reason):
        self.state, self.error, self.target = "ERROR", reason, None

    def stop(self):
        self.state, self.target = "STOPPED", None

    def snapshot(self):
        return {"state": self.state, "target": self.target, "position": self.position,
                "laps": self.completed_laps, "delivered_samples": self.delivered_samples,
                "task": vars(self.task) if self.task else None, "error": self.error}
