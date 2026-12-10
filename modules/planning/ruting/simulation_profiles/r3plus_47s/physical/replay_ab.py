"""Replay the first A-to-B section through the controller selected on the robot."""
import json
import math
from pathlib import Path
import re
import runpy
import sys
import tempfile

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
from pharmacy_ros2.station_plan import direction_sections, path_values


def main():
    project, log, report = map(Path, sys.argv[1:])
    events = [json.loads(line) for line in (log / "telemetry.jsonl").read_text().splitlines()]
    departure = next(e for e in events if e["topic"] == "/pharmacy/state" and
                     e["data"].get("position") == "A" and e["data"].get("target") == "B")
    plan = next(e for e in events if e["topic"] == "/pharmacy/commanded_path"
                and e["monotonic"] >= departure["monotonic"])
    poses = [e for e in events if e["topic"] == "/test/map_pose"]
    start = min(poses, key=lambda e: abs(e["monotonic"] - plan["monotonic"]))["data"]
    controller = re.search(r"Following section to B with (\w+)",
                           (log / "launch.log").read_text(errors="replace"))[1]
    path = NavPath()
    for x, y, yaw in plan["data"]["poses"]:
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        path.poses.append(p)
    sections = direction_sections(path)
    section = path_values(sections[0])
    lidar = json.loads((project / "config/r3plus_simulation.json").read_text())["lidar"]
    fixture = dict(lidar, start_pose=start, frame="map",
                   poses=[[x, y, 0., 0., 0., math.sin(yaw/2), math.cos(yaw/2)] for x, y, yaw in section])
    print(f"Replay {controller}, section 1/{len(sections)}, start {start}, end {section[-1]}", flush=True)
    runner = runpy.run_path(str(project / "tools/check_dynamic_navigation.py"))["main"]
    runner.__globals__["tracking_profile"] = lambda *_: controller
    with tempfile.TemporaryDirectory() as directory:
        recorded = Path(directory) / "fixture.json"
        recorded.write_text(json.dumps(fixture))
        sys.argv = [sys.argv[0], "--mode", "fixed_path", "--amcl", "--recorded-path",
                    str(recorded), "--timeout", "45", "--report-dir", str(report)]
        return runner()


if __name__ == "__main__":
    sys.exit(main())
