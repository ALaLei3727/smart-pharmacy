import os
import tempfile
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, LogInfo, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from pharmacy_ros2.navigation_config import build_parameters


def configure(context):
    # 合并车体参数和 Nav2 默认值，让本次启动的规划器与控制器读取同一份配置。
    share = Path(get_package_share_directory("pharmacy_ros2"))
    preview = LaunchConfiguration("preview").perform(context).lower() == "true"
    vehicle = yaml.safe_load(Path(LaunchConfiguration("vehicle_file").perform(context)).read_text())
    defaults = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
    parameters = build_parameters(defaults, vehicle, share, preview)
    localization = LaunchConfiguration("localization").perform(context).lower() == "true"
    localization_only = LaunchConfiguration("localization_only").perform(context).lower() == "true"
    laser_odometry = LaunchConfiguration("use_laser_odometry").perform(context).lower() == "true"
    if localization_only and not localization:
        raise ValueError("localization_only requires localization:=true")
    simulated = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    for name, node in parameters.items():
        p = node.get("ros__parameters", node.get(name, {}).get("ros__parameters"))
        if p is not None:
            p["use_sim_time"] = simulated
    parameters["map_server"]["ros__parameters"]["yaml_filename"] = LaunchConfiguration("map").perform(context)
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", prefix="pharmacy_nav_", delete=False) as out:
        yaml.safe_dump(parameters, out)
        parameter_file = out.name
    # A preview never publishes on the physical chassis velocity topic.
    velocity = "/pharmacy/preview/cmd_vel" if preview else (
        LaunchConfiguration("navigation_command_topic").perform(context))
    car = vehicle["model"] == "ackermann"
    nodes = []
    if not localization_only:
        nodes.append(ExecuteProcess(cmd=[sys.executable, "-m", "pharmacy_ros2.keepout"], output="screen"))
    if laser_odometry:
        nodes.append(Node(
            package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node",
            name="pharmacy_laser_odometry", output="screen",
            arguments=["--ros-args", "--log-level", "warn"],
            parameters=[{
                "laser_scan_topic": "/scan", "odom_topic": "/odom",
                "base_frame_id": vehicle["base_frame"],
                "odom_frame_id": vehicle["odom_frame"],
                "publish_tf": True, "init_pose_from_topic": "",
                "freq": 20.0, "use_sim_time": simulated,
            }],
        ))
    for package, executable, name, remaps in (
        ("nav2_map_server", "map_server", "map_server", []),
        ("nav2_amcl", "amcl", "amcl", []),
        ("nav2_planner", "planner_server", "planner_server", []),
        ("nav2_controller", "controller_server", "controller_server",
         [("cmd_vel", velocity if car else "/pharmacy/cmd_vel_raw")]),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator", []),
        ("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother",
         [("cmd_vel", "/pharmacy/cmd_vel_raw"), ("cmd_vel_smoothed", velocity)]),
    ):
        if localization_only and name not in ("map_server", "amcl"):
            continue
        if name == "amcl" and not localization:
            continue
        if car and name == "velocity_smoother":
            continue
        nodes.append(Node(package=package, executable=executable, name=name,
                          output="screen", parameters=[parameter_file], remappings=remaps))
    nodes.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="pharmacy_navigation_lifecycle", output="screen",
        parameters=[{"autostart": True, "node_names": ["map_server", "amcl"] if localization_only else [
            "map_server", *(["amcl"] if localization else []), "planner_server", "controller_server",
            "bt_navigator", *([] if car else ["velocity_smoother"]),
        ]}],
    ))
    pose = vehicle.get("laser_pose")
    if pose is not None:
        if len(pose) != 6:
            raise ValueError("laser_pose must be [x,y,z,roll,pitch,yaw]")
        arguments = []
        for name, value in zip(("x", "y", "z", "roll", "pitch", "yaw"), pose):
            arguments.extend(["--" + name, str(value)])
        nodes.append(Node(package="tf2_ros", executable="static_transform_publisher",
                          name="pharmacy_laser_extrinsic",
                          arguments=arguments + ["--frame-id", vehicle["base_frame"], "--child-frame-id", "laser"]))

    def remove_parameters(_context):
        try:
            os.unlink(parameter_file)
        except FileNotFoundError:
            pass
        return []

    description = "Waypoint localization only; no motion nodes" if localization_only else "Autonomous navigation; velocity output: " + velocity
    return [LogInfo(msg=description),
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_parameters)]))] + nodes


def generate_launch_description():
    share = Path(get_package_share_directory("pharmacy_ros2"))
    return LaunchDescription([
        DeclareLaunchArgument("preview", default_value="true"),
        DeclareLaunchArgument("navigation_command_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("map", default_value=str(share / "maps/competition.yaml")),
        DeclareLaunchArgument("vehicle_file", default_value=str(share / "config/vehicle.yaml")),
        DeclareLaunchArgument("localization", default_value="true"),
        DeclareLaunchArgument("localization_only", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_laser_odometry", default_value="false"),
        OpaqueFunction(function=configure),
    ])
