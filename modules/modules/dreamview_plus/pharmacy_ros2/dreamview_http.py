"""Workbench HTTP transport and telemetry store."""

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address
import json
from pathlib import Path
from queue import Full, Queue
from threading import Lock
import time
from urllib.parse import urlsplit

from .dreamview_keyboard import KeyboardSession


class Telemetry:
    def __init__(self, trace_points):
        self.lock = Lock()
        self.state = {"mode": "monitor", "status": "等待 ROS 数据", "map": None, "pose": None,
                      "plan": [], "local": [], "goal": None, "ready": False, "speed": None,
                      "task": None, "maps": [], "live": False}
        self.trace = deque(maxlen=trace_points)
        self.logs = deque(maxlen=150)
        self.commands = Queue(maxsize=16)
        self.keyboard = KeyboardSession()
        self.map_png = None
        self.camera = None

    def snapshot(self):
        with self.lock:
            return dict(self.state, trace=list(self.trace), logs=list(self.logs),
                        camera=self.camera is not None)


def serve(telemetry, frontend, port, *, bind="127.0.0.1", client="127.0.0.1", control_network=None, trace=None):
    assets = {"/": ("index.html", "text/html; charset=utf-8"),
              "/style.css": ("style.css", "text/css; charset=utf-8"),
              "/app.js": ("app.js", "text/javascript; charset=utf-8")}
    assets = {url: (Path(frontend, file).read_bytes(), mime)
              for url, (file, mime) in assets.items()}
    commands = {"goal", "drive", "cancel", "initial_pose", "select_map", "save_waypoint", "set_camera",
                "start_mapping", "finish_mapping", "save_map", "clear_trace", "start_mission"}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def respond(self, status, data=b"", mime="application/json; charset=utf-8"):
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy",
                             "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                return False
            return True

        def respond_state(self):
            started = encoded = time.monotonic()
            code, size, outcome = None, None, "encode_error"
            try:
                data = json.dumps(dict(telemetry.snapshot(), read_only=False),
                                  ensure_ascii=False).encode()
                encoded = time.monotonic()
                code, size, outcome = 200, len(data), "send_error"
                if self.respond(code, data):
                    outcome = "sent"
            finally:
                if trace is not None:
                    trace.http_result(started, encoded, code, size, outcome)

        def do_GET(self):
            if not self.allowed_client():
                return self.respond(403)
            path = urlsplit(self.path).path
            if path in assets:
                return self.respond(200, *assets[path])
            if path == "/api/state":
                return self.respond_state()
            if path in ("/api/map", "/api/camera"):
                with telemetry.lock:
                    image = telemetry.map_png if path.endswith("map") else telemetry.camera
                mime = "image/png" if path.endswith("map") else "image/jpeg"
                return self.respond(200, image, mime) if image else self.respond(404)
            self.respond(404)

        def allowed_client(self):
            port = self.server.server_port
            hosts = {f"{bind}:{port}"}
            if bind == "127.0.0.1":
                hosts.add(f"localhost:{port}")
            peer = self.client_address[0]
            return self.headers.get("Host") in hosts and (
                peer == client or control_network is not None and IPv4Address(peer) in control_network)

        def do_POST(self):
            if (not self.allowed_client()
                    or self.headers.get("Origin") != f"http://{self.headers.get('Host')}"
                    or self.headers.get("Content-Type") != "application/json"):
                return self.respond(403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 2048 or self.path not in ("/api/command", "/api/keyboard"):
                    return self.respond(400)
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    return self.respond(400)
                if self.path == "/api/keyboard":
                    return self.respond(202 if telemetry.keyboard.accept(data) else 409)
                if data.get("action") not in commands:
                    return self.respond(400)
                telemetry.commands.put_nowait(data)
            except (ValueError, TypeError):
                return self.respond(400)
            except Full:
                return self.respond(503)
            self.respond(202)

    return ThreadingHTTPServer((bind, port), Handler)
