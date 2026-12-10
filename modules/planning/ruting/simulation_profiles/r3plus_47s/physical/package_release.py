"""Assemble the physical ROS workspace from the same snapshot used by run_sim.sh."""
import argparse
import hashlib
from io import BytesIO
from pathlib import Path
import tarfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    runtime = here.parents[5] / "runtime" / "pharmacy_ros2"
    files = {}
    with tarfile.open(here.parent / "tested_source.tar.gz") as archive:
        for entry in archive:
            if entry.isfile():
                files["src/" + entry.name] = archive.extractfile(entry).read()
    pkg = "src/pharmacy_ros2/"
    for path in (here.parent / "pace_controller").iterdir():
        if path.is_file():
            files["src/pace_controller/" + path.name] = path.read_bytes()
    for path in (here / "pharmacy_ros2/pharmacy_ros2").glob("*.py"):
        files[pkg + "pharmacy_ros2/" + path.name] = path.read_bytes()
    files[pkg + "pharmacy_ros2/station_plan.py"] = (
        here.parents[2] / "pharmacy_ros2/station_plan.py").read_bytes()
    for name in ("pharmacy_ros2/c30d_driver_node.py", "pharmacy_ros2/c30d_protocol.py",
                 "tools/video_test.py", "tools/plot_live_navigation.py",
                 "tools/check_dynamic_navigation.py", "tools/sim_lab_return.py", "start_pharmacy.sh"):
        files[pkg + name] = (runtime / name).read_bytes()
    files[pkg + "pharmacy_ros2/simulation_core.py"] = (
        here.parent / "pharmacy_ros2/pharmacy_ros2/simulation_core.py").read_bytes()

    def replace(name, old, new):
        data = files[pkg + name]
        if data.count(old.encode()) != 1:
            raise ValueError(f"Unexpected source in {name}: {old}")
        files[pkg + name] = data.replace(old.encode(), new.encode())

    replace("setup.py", 'glob("config/r3plus_simulation.json")', 'glob("config/*.json")')
    replace("config/vehicle.yaml", "b_station_yaw_deg: 155",
            "b_station_yaw_deg: 155\n"
            "b_arrival_xy_tolerance: 0.10\n"
            "b_arrival_yaw_deg: 22\n"
            "a_to_b_retreat_distances: [0.84, 0.72, 0.60, 0.48, 0.36, 0.24]\n"
            "c_to_b_retreat_distances: [0.32, 0.24, 0.16]\n"
            "b_straight_entry_length: 0.36\n"
            "a_to_b_entry_yaws_deg: [25, 40, 55]")
    replace("pharmacy_ros2/navigation_config.py", "Path(__file__).resolve().parents[1]",
            "Path(share)")
    replace("pharmacy_ros2/navigation_config.py", "controller[name] = dict(controller[profile],",
            'controller[name] = dict(controller[profile], plugin="pharmacy/AckermannTransit", '
            'minimum_turning_radius=float(vehicle["minimum_turning_radius"]),')
    replace("pharmacy_ros2/navigation_config.py", '            for profile in ("FollowPath", "ForwardRelease"):',
            '            if vehicle.get("a_to_b_retreat_distances"):\n'
            '                controller["controller_plugins"].append("PickupBendTransit")\n'
            '                controller["PickupBendTransit"] = dict(controller["PickupBend"],\n'
            '                    plugin="pharmacy/AckermannTransit",\n'
            '                    minimum_turning_radius=float(vehicle["minimum_turning_radius"]),\n'
            '                    desired_linear_vel=.23, min_lookahead_dist=.32, max_lookahead_dist=.39,\n'
            '                    regulated_linear_scaling_min_speed=.13,\n'
            '                    enforce_path_direction=True)\n'
            '                controller["controller_plugins"].append("PickupSBendTransit")\n'
            '                controller["PickupSBendTransit"] = dict(controller["PickupBendTransit"],\n'
            '                    curvature_preview_dist=.30, left_feedforward_gain=.78,\n'
            '                    section_speed_limit=.12)\n'
            '            for profile in ("FollowPath", "ForwardRelease"):')
    # Physical navigation trials use the timed recognition fallback.
    replace("launch/pharmacy.launch.py", "from launch import LaunchDescription",
            "from launch.conditions import IfCondition\nfrom launch.substitutions import EnvironmentVariable\n"
            "from launch import LaunchDescription")
    for marker in ('package="v4l2_camera"', 'executable="qr_task_node"', 'executable="lab_ocr_node"'):
        replace("launch/pharmacy.launch.py", marker, marker +
                ', condition=IfCondition(EnvironmentVariable("PHARMACY_VISION", default_value="true"))')
    files["physical.sh"] = (here / "physical.sh").read_bytes()
    files = {name: data.replace(b"\r\n", b"\n") if name.endswith((".sh", ".py")) else data
             for name, data in files.items()}
    files["SHA256SUMS"] = "".join(f"{hashlib.sha256(data).hexdigest()}  {name}\n"
                                  for name, data in sorted(files.items())).encode()
    with tarfile.open(args.output, "w:gz") as archive:
        for name, data in sorted(files.items()):
            info = tarfile.TarInfo("r3_single_pass/" + name)
            info.size = len(data)
            info.mode = 0o755 if name.endswith(".sh") else 0o644
            archive.addfile(info, BytesIO(data))


if __name__ == "__main__":
    main()
