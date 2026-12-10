"""Read and update the mission-compatible points for a single map."""

import math
from pathlib import Path
import shutil
from tempfile import NamedTemporaryFile
import time

import yaml


STATIONS = ("START", "QR1", "C", "A", "B", "QR2", "LAB1", "LAB2", "LAB3", "LAB4")


def read_route(path):
    if not path.exists():
        return {}
    route = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(route, dict) or not isinstance(route.get("coordinates", {}), dict):
        raise ValueError("点位文件格式无效")
    return route


def valid_pose(values):
    return (isinstance(values, (list, tuple)) and len(values) == 3
            and all(type(value) in (float, int) and math.isfinite(value) for value in values))


def points_for_display(route, base_frame, body_offset):
    frame = route.get("reference_base_frame", base_frame)
    if frame not in (base_frame, "legacy_body_center"):
        raise ValueError("点位文件的车体坐标系不匹配")
    points = {}
    for name in STATIONS:
        pose = route.get("coordinates", {}).get(name)
        if not valid_pose(pose):
            continue
        x, y, yaw = pose
        if frame == "legacy_body_center":
            x -= body_offset * math.cos(yaw)
            y -= body_offset * math.sin(yaw)
        points[name] = [x, y, yaw]
    return points


def write_waypoint(path, name, pose, base_frame):
    if name not in STATIONS or not valid_pose(pose):
        raise ValueError("比赛点位或坐标无效")
    route = read_route(path)
    if route.get("reference_base_frame", base_frame) != base_frame:
        raise ValueError("保存前需把点位转换到现用车体坐标系")
    route["reference_base_frame"] = base_frame
    route.setdefault("coordinates", {})[name] = list(pose)
    recorded = route.get("recorded_points") or []
    route["recorded_points"] = [point for point in STATIONS if point == name or point in recorded]
    route["calibrated"] = False
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        shutil.copy2(path, path.with_name(f"{path.name}.bak.{time.time_ns()}"))
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as output:
        temporary = Path(output.name)
    try:
        temporary.write_text(yaml.safe_dump(route, sort_keys=False, allow_unicode=True), encoding="utf-8")
        if path.exists():
            shutil.copymode(path, temporary)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
    return route
