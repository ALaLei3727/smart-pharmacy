"""Import only named goals; never import recorded trajectories or velocities."""
import hashlib
import json
from pathlib import Path
import shutil

import yaml


def main():
    # 地图元数据与栅格图像配套导入，分辨率和原点决定旧点位落在哪个像素。
    project = Path(__file__).resolve().parents[1]
    workspace = project.parents[1]
    runtime = workspace / "runtime_files"
    source = workspace / "outputs/new_map_branch2_candidate_20261017/map.pgm"
    expected = "3f52e7387c0bea107b6afafed7c8d3a3e9627ab1afc0c6246a1d064cd34ab239"
    if hashlib.sha256(source.read_bytes()).hexdigest() != expected:
        raise ValueError("Unexpected competition map")
    main_route = json.loads((runtime / "recorded_route.json").read_text(encoding="utf-8-sig"))
    points = main_route["points"]
    goals = {}
    for name, old_name in (("START", "START"), ("QR1", "QR"), ("QR2", "OCR2"),
                           ("A", "A"), ("B", "B"), ("C", "C"), ("LAB4", "LAB4")):
        p = points[old_name]
        goals[name] = [p["x"], p["y"], p["yaw_rad"]]
    for i in range(1, 4):
        branch = json.loads((runtime / ("branch_route_%d.json" % i)).read_text(encoding="utf-8-sig"))
        if branch["map"]["sha256"] != main_route["map"]["sha256"]:
            raise ValueError("Map mismatch in branch %d" % i)
        p = branch["points"][str(i)]
        goals["LAB%d" % i] = [p["x"], p["y"], p["yaw_rad"]]
    shutil.copy2(source, project / "maps/competition.pgm")
    data = {
        "calibrated": False,
        "map_file_sha256": expected,
        "source": "Old vehicle named goals only, same fixed map; new base/footprint not calibrated",
        "reference_base_frame": main_route["base_frame"],
        "notes": [
            "LAB2 includes an earlier untested 0.08m left shift",
            "LAB4 includes an earlier untested 0.08m forward shift",
            "No recorded paths, steering or velocity samples are used",
        ],
        "coordinates": goals,
    }
    (project / "config/route.yaml").write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    print("Imported map and %d reference goals; calibrated=false" % len(goals))


if __name__ == "__main__":
    main()
