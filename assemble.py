"""Export the editable pharmacy modules as a conventional ROS 2 package."""
import argparse
import math
from pathlib import Path
import shutil

import yaml

ROOT = Path(__file__).resolve().parent


def export(destination):
    planning = ROOT / "modules/planning"
    destination = destination.resolve()
    if destination.exists():
        raise FileExistsError(f"Choose a new export directory: {destination}")
    if destination.is_relative_to(ROOT):
        raise ValueError("Choose an export directory outside the project")
    base, maps, route, visual, obstacle = (
        planning / name for name in ("planning_base", "planning_map", "ruting", "visual", "obstacle")
    )

    def config(module):
        return yaml.safe_load((module / "config.txt").read_text(encoding="utf-8"))

    vehicle = config(base)
    obstacle_settings = config(obstacle)
    vehicle.update(obstacle_settings["vehicle"])
    route_data = config(route)
    if route_data["reference_base_frame"] == "legacy_body_center":
        # 旧点位记录的是车身中心。沿各点车头方向退回车身中心到后轴的距离，得到后轴中心的地图坐标。
        offset = vehicle["body_center_ahead_of_axle"]
        for pose in route_data["coordinates"].values():
            pose[0] -= offset * math.cos(pose[2])
            pose[1] -= offset * math.sin(pose[2])
        route_data["reference_base_frame"] = vehicle["base_frame"]
    elif route_data["reference_base_frame"] != vehicle["base_frame"]:
        raise ValueError("Unknown waypoint reference frame")
    destination.parent.mkdir(parents=True, exist_ok=True)
    import tempfile
    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        pkg = Path(temp) / "pharmacy_ros2"
        ignore_bytecode = shutil.ignore_patterns("__pycache__", "*.pyc")
        shutil.copytree(ROOT / "runtime/pharmacy_ros2", pkg, ignore=ignore_bytecode)
        dreamview = ROOT / "modules/dreamview_plus"
        for folder in (base, route, visual, obstacle, maps, dreamview):
            for name in ("pharmacy_ros2", "tools", "config"):
                if (folder / name).is_dir():
                    shutil.copytree(folder / name, pkg / name, dirs_exist_ok=True,
                                    ignore=ignore_bytecode)
        shutil.copytree(dreamview / "frontend", pkg / "dreamview_frontend")
        shutil.copytree(ROOT / "log", pkg / "log")
        (pkg / "maps").mkdir()
        map_config = config(maps)
        image = Path(map_config["image"])
        if image.is_absolute() or ".." in image.parts:
            raise ValueError("Map image must be relative to planning_map")
        (pkg / "maps" / image).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(maps / image, pkg / "maps" / image)
        for path, value in (
            ("maps/competition.yaml", map_config), ("config/route.yaml", route_data),
            ("config/vehicle.yaml", vehicle),
            ("config/dreamview.yaml", config(dreamview)),
        ):
            (pkg / path).write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")
        # 识别和避障节点直接导入这些设置，单独用 ros2 run 启动时也能读到同一份配置。
        (pkg / "pharmacy_ros2/module_settings.py").write_text(
            f"VISUAL = {config(visual)!r}\nCOSTMAP = {obstacle_settings['costmap']!r}\n",
            encoding="utf-8",
        )
        pkg.rename(destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    export(parser.parse_args().destination)
