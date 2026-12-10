"""Calibrate stationary gyro bias before using it for chassis heading."""
import math

MAX_STATIONARY_GYRO_BIAS = 0.35


class HeadingFeedback:
    def __init__(self, sign=1., calibration_seconds=1.5):
        if sign not in (-1., 1.) or calibration_seconds <= 0.:
            raise ValueError("Invalid gyro sign or calibration time")
        self.sign = sign
        self.calibration_seconds = calibration_seconds
        self.samples = []
        self.started = None
        self.bias = None

    @property
    def ready(self):
        return self.bias is not None

    def update(self, gyro, encoder_v, encoder_w, commanded_v, commanded_w, now):
        if not all(math.isfinite(value) for value in
                   (gyro, encoder_v, encoder_w, commanded_v, commanded_w, now)):
            raise ValueError("Nonfinite chassis feedback")
        if self.ready:
            return self.sign * (gyro - self.bias)
        stationary = (abs(encoder_v) < .01 and abs(encoder_w) < .03
                      and abs(commanded_v) < .001 and abs(commanded_w) < .001
                      and abs(gyro) < MAX_STATIONARY_GYRO_BIAS)
        if not stationary:
            # 零偏取自连续静止的样本，中途动车就重新积累。
            self.samples.clear()
            self.started = None
            return None
        if self.started is None:
            self.started = now
        self.samples.append(gyro)
        if now - self.started >= self.calibration_seconds and len(self.samples) >= 30:
            average = sum(self.samples) / len(self.samples)
            variance = sum((v-average)**2 for v in self.samples) / len(self.samples)
            if math.sqrt(variance) < .01:
                self.bias = average
                self.samples.clear()
                return 0.
            self.samples.clear()
            self.started = None
        return None
