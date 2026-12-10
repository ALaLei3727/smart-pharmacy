"""One stopped, localized retry for one navigation leg."""


class LegRecovery:
    def __init__(self):
        self.started = None

    def begin(self, now):
        if self.started is not None:
            raise ValueError("重规划后跟踪仍失败")
        self.started = now

    def stopped(self, now, still_since, odom_at):
        if now - self.started >= 5.:
            raise ValueError("等待停稳超时")
        return (still_since is not None and 0 <= now - odom_at <= .25
                and odom_at - max(still_since, self.started) >= .35)
