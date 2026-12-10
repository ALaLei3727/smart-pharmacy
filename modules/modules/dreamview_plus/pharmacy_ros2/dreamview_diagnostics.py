"""Bounded JSONL recording for Dreamview navigation and HTTP diagnostics."""

import json
import logging
from logging.handlers import RotatingFileHandler
from queue import Full, Queue
from threading import Lock, Thread
import time
from uuid import uuid4


def age(now, last):
    return round(now - last, 3) if last is not None and last > 0 else None


class NavigationTrace:
    def __init__(self, directory):
        self.session = uuid4().hex
        self.file = RotatingFileHandler(
            directory / "dreamview_navigation.jsonl", maxBytes=2 * 1024 * 1024,
            backupCount=2, encoding="utf-8", delay=True)
        self.queue = Queue(maxsize=256)
        self.worker = Thread(target=self.write_records, daemon=True)
        self.worker.start()
        self.http_lock = Lock()
        self.http_at = {}

    def record(self, event, **fields):
        record = dict(time=time.time(), monotonic=time.monotonic(),
                      session=self.session, event=event, **fields)
        try:
            self.queue.put_nowait(record)
        except Full:
            # A blocked filesystem must not block navigation or the HTTP server.
            pass

    def write_records(self):
        try:
            for record in iter(self.queue.get, None):
                data = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
                self.file.handle(logging.makeLogRecord({"msg": data}))
        finally:
            self.file.close()

    def http_result(self, started, encoded, code, size, outcome):
        now = time.monotonic()
        elapsed = now - started
        category = "slow" if outcome == "sent" and elapsed >= .25 else outcome
        with self.http_lock:
            if now - self.http_at.get(category, -float("inf")) < 1:
                return
            self.http_at[category] = now
        self.record("http_state", started_at_monotonic=started, outcome=category, status=code,
                    bytes=size, elapsed_ms=round(elapsed * 1000, 1),
                    snapshot_encode_ms=round((encoded - started) * 1000, 1))

    def close(self):
        try:
            self.queue.put(None, timeout=1)
        except Full:
            return
        self.worker.join(timeout=2)
