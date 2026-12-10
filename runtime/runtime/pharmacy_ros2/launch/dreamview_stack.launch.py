"""Start one Nav2 or SLAM stack for Dreamview without starting the contest task."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from pharmacy_ros2.dreamview_keyboard import CHASSIS_TOPIC, NAV_TOPIC


def configure(context):
    share = Path(get_package_share_directory("pharmacy_ros2"))
    vehicle_file = LaunchConfiguration("vehicle_file").perform(context)
    vehicle = yaml.safe_load(Path(vehicle_file).read_text())
    laser_odometry = LaunchConfiguration("use_laser_odometry")
    laser_enabled = laser_odometry.perform(context).lower() == "true"

    def include(name, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / name)),
            launch_arguments=arguments.items(),
        )

    nodes = [
        include("c30d.launch.py", vehicle_file=vehicle_file, use_laser_odometry=laser_odometry,
                chassis_enabled=LaunchConfiguration("chassis_enabled"),
                chassis_command_topic=CHASSIS_TOPIC,
                chassis_port=LaunchConfiguration("chassis_port")),
        include("lidar.launch.py", serial_port=LaunchConfiguration("lidar_port")),
    ]
    if LaunchConfiguration("mode").perform(context) == "navigation":
        nodes.append(include("navigation.launch.py", vehicle_file=vehicle_file,
                             preview=LaunchConfiguration("preview"), use_laser_odometry=laser_odometry,
                             navigation_command_topic=NAV_TOPIC,
                             map=LaunchConfiguration("map")))
        if LaunchConfiguration("chassis_enabled").perform(context).lower() == "true":
            nodes.append(Node(
                package="pharmacy_ros2", executable="task_state_node", name="pharmacy_task_state",
                output="screen", parameters=[{"vehicle_file": vehicle_file, "laps": int(vehicle.get("competition_laps", 3)),
                    "route_file": LaunchConfiguration("route_file"), "command_topic": NAV_TOPIC}],
                remappings=[("/pharmacy/qr_task", "~/unused_qr"), ("/pharmacy/lab_wait", "~/unused_lab")]))
        return nodes

    arguments = []
    for key, value in zip(("x", "y", "z", "roll", "pitch", "yaw"), vehicle["laser_pose"]):
        arguments.extend(["--" + key, str(value)])
    nodes.append(Node(package="tf2_ros", executable="static_transform_publisher",
                      name="pharmacy_laser_extrinsic", arguments=arguments +
                      ["--frame-id", vehicle["base_frame"], "--child-frame-id", "laser"]))
    if laser_enabled:
        nodes.append(Node(
            package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node",
            name="pharmacy_laser_odometry", parameters=[{
                "laser_scan_topic": "/scan", "odom_topic": "/odom", "publish_tf": True,
                "base_frame_id": vehicle["base_frame"], "odom_frame_id": vehicle["odom_frame"],
                "init_pose_from_topic": "", "freq": 20.0,
            }],
        ))
    slam_share = Path(get_package_share_directory("slam_toolbox"))
    nodes.extend([
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
             output="screen", parameters=[
                 str(slam_share / "config/mapper_params_online_async.yaml"), {
                     "use_sim_time": False, "base_frame": vehicle["base_frame"],
                     "odom_frame": vehicle["odom_frame"], "map_frame": "map",
                     "scan_topic": "/scan", "map_update_interval": 2.0, "resolution": .02,
                     "enable_interactive_mode": False,
                 }]),
        Node(package="nav2_map_server", executable="map_saver_server", name="map_saver",
             output="screen", parameters=[{"map_subscribe_transient_local": True}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="pharmacy_map_saver_lifecycle",
             parameters=[{"autostart": True, "node_names": ["map_saver"]}]),
    ])
    return nodes


def generate_launch_description():
    defaults = {
        "mode": "navigation", "preview": "true", "map": "", "vehicle_file": "", "route_file": "",
        "chassis_enabled": "false", "chassis_port": "/dev/ttyACM0",
        "lidar_port": "/dev/ttyACM0",
        "use_laser_odometry": "false",
    }
    return LaunchDescription([DeclareLaunchArgument(key, default_value=value)
                              for key, value in defaults.items()] +
                             [OpaqueFunction(function=configure)])
