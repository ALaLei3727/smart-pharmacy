"""Serve the competition map and recorded test telemetry on a development PC."""

from argparse import ArgumentParser
from datetime import datetime
from io import BytesIO
import json
import math
from pathlib import Path
from queue import Empty
import sys
from threading import Event, Thread

from PIL import Image
import yaml

from pharmacy_ros2.dreamview_http import Telemetry, serve
from pharmacy_ros2.dreamview_waypoints import STATIONS, points_for_display, read_route, valid_pose

MODULE = Path(__file__).resolve().parent
PROJECT = MODULE.parents[1]
sys.path.append(str(PROJECT))
from runtime.pharmacy_ros2.pharmacy_ros2.teleop_core import HeldKeysCommand


def preview(port):
    maps = PROJECT / "modules/planning/planning_map"
    config = yaml.safe_load((maps / "config.txt").read_text(encoding="utf-8"))
    grid = Image.open(maps / config["image"]).convert("L")
    map_image = Image.new("RGB", grid.size)
    palette = [(193, 193, 193) if pixel > 205 else (28, 28, 28) if pixel < 90
               else (25, 30, 37) for pixel in range(256)]
    map_image = grid.convert("P")
    map_image.putpalette([channel for color in palette for channel in color])
    encoded = BytesIO()
    map_image.save(encoded, format="PNG")
    report = PROJECT / "test_reports/pharmacy_global_3Oqod3Jq_repeat/dynamic_mission_trace.json"
    samples = json.loads(report.read_text(encoding="utf-8")) if report.exists() else []
    # Use recorded simulated poses, and a separate editable demonstration route.
    poses = [row[1:4] for row in samples]
    route = read_route(PROJECT / "modules/planning/ruting/config.txt")
    vehicle = yaml.safe_load((PROJECT / "modules/planning/planning_base/config.txt").read_text(encoding="utf-8"))
    points = points_for_display(route, vehicle["base_frame"], vehicle["body_center_ahead_of_axle"])
    waypoints = {"competition": points}
    route_line = [points[name] for name in ("START", "QR1", "C", "A", "B", "QR2")]
    web = Telemetry(3500)
    web.map_png = encoded.getvalue()
    web.state.update(mode="demo", status="本地演示 · 历史仿真轨迹",
                     live=False, ready=True, managed=True, maps=["competition"],
                     waypoints=points, can_mark=True, can_capture=True,
                     selected="competition", can_save=False, can_drive=False, scan=False,
                     map={"width": grid.width, "height": grid.height, "revision": 1,
                          **{key: config[key] for key in ("resolution", "origin")}},
                     pose=poses[0] if poses else points["START"], plan=route_line)
    stop = Event()

    def note(message, level="INFO"):
        web.logs.append({"time": datetime.now().strftime("%H:%M:%S"), "level": level,
                         "source": "preview", "message": message})
        web.state["status"] = message

    def worker():
        index = 0
        keyboard = HeldKeysCommand()
        manual_started = False
        with web.lock:
            note("竞赛地图已加载")
            note("已载入历史仿真轨迹", "DEBUG")
        while not stop.wait(.05):
            with web.lock:
                mode = web.state["mode"]
                active, keys, paused = web.keyboard.set_available(mode in ("demo", "mapping"))
                web.state.update(keyboard_available=True, keyboard_active=active, keyboard_paused=paused)
                keyboard.update(keys)
                speed, yaw_rate = keyboard.velocity()
                if active:
                    manual_started = True
                    x, y, yaw = web.state["pose"]
                    web.state["pose"] = [x + .05 * speed * math.cos(yaw),
                                         y + .05 * speed * math.sin(yaw), yaw + .05 * yaw_rate]
                if active or manual_started:
                    web.state.update(speed=speed, can_capture=mode == "demo" and speed == 0)
                    if speed:
                        web.trace.append(web.state["pose"])
                elif mode == "demo" and index < len(poses):
                    point = poses[index]
                    if not web.trace or math.dist(web.trace[-1][:2], point[:2]) > .015:
                        web.trace.append(point)
                    web.state["pose"] = point
                    index += 5
                try:
                    command = web.commands.get_nowait()
                except Empty:
                    continue
                action = command["action"]
                if action == "clear_trace":
                    web.trace.clear()
                elif action == "cancel":
                    web.state.update(plan=[], goal=None)
                elif action in ("select_map", "finish_mapping"):
                    web.keyboard.set_available(False)
                    selected = command.get("name", web.state["selected"])
                    if selected not in web.state["maps"]:
                        continue
                    web.state.update(mode="demo", ready=True, can_save=False,
                                     selected=selected, can_mark=True, can_capture=True,
                                     waypoints=waypoints.get(selected, {}))
                    web.state["map"] = dict(web.state["map"], revision=web.state["map"]["revision"] + 1)
                    note("演示地图已载入")
                elif action == "start_mapping":
                    web.keyboard.set_available(False)
                    web.state.update(mode="mapping", ready=False, can_save=True, goal=None, plan=[],
                                     waypoints={}, can_mark=False, can_capture=False)
                    note("演示建图模式")
                elif action == "save_map":
                    web.keyboard.set_available(False)
                    name = command.get("name", "").strip()
                    if name and name not in web.state["maps"]:
                        web.state["maps"] = [*web.state["maps"], name]
                        note("演示地图已加入列表")
                    else:
                        note("地图名为空或已存在", "ERROR")
                elif action == "save_waypoint":
                    name = command.get("name")
                    if (mode != "demo" or name not in STATIONS
                            or command.get("map_revision") != web.state["map"]["revision"]):
                        note("演示点位无效或地图已切换", "ERROR")
                        continue
                    if command.get("source") == "vehicle":
                        point = web.state["pose"]
                    else:
                        point = [command.get(key) for key in ("x", "y", "yaw")]
                    if not valid_pose(point):
                        note("演示位姿无效", "ERROR")
                        continue
                    saved = {**waypoints.get(web.state["selected"], {}), name: list(point)}
                    waypoints[web.state["selected"]] = saved
                    web.state["waypoints"] = saved
                    note(f"已保存演示点位 {name}")
                elif action in ("goal", "initial_pose"):
                    try:
                        point = [float(command[key]) for key in ("x", "y", "yaw")]
                        if not all(math.isfinite(value) for value in point):
                            raise ValueError
                    except (ValueError, KeyError, TypeError):
                        note("位姿坐标无效", "ERROR")
                        continue
                    if action == "goal":
                        web.state.update(goal=point, plan=[web.state["pose"], point])
                        note("选点已记录 · 本地演示")
                    else:
                        web.state.update(pose=point, goal=None, plan=[])
                        web.trace.clear()
                        index = len(poses)
                        note("演示初始位姿已设置")

    server = serve(web, MODULE / "frontend", port)
    updater = Thread(target=worker, daemon=True)
    updater.start()
    print(f"Dreamview preview http://127.0.0.1:{server.server_port}", flush=True)
    try:
        server.serve_forever()
    finally:
        stop.set()
        server.server_close()
        updater.join()


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8888)
    preview(parser.parse_args().port)
