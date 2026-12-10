"""Hold neutral before motion, without claiming steering position feedback."""


class StartupCentering:
    # 起步前给舵机留出回正时间。这里根据车速确认静止，实际前轮角度需要转角反馈才能测出。
    def __init__(self, duration=2.0):
        self.duration = duration
        self.still_since = None
        self.complete = False

    def update(self, now, speed):
        if self.complete:
            return True
        if abs(speed) >= .02:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        elif now-self.still_since >= self.duration:
            self.complete = True
        return self.complete
