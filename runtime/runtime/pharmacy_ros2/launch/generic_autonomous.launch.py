"""Hardware-agnostic autonomous entry point.

This launch file intentionally does not start a chassis driver, lidar driver,
camera driver, or other vendor-specific hardware process. Hardware owners must
provide the ROS interfaces documented in docs/HARDWARE_INTERFACE.md.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    share = Path(get_package_share_directory("pharmacy_ros2"))

    def include(name, arguments=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / name)),
            launch_arguments=(arguments or {}).items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument("preview", default_value="true"),
        DeclareLaunchArgument(
            "vehicle_file",
            default_value=str(share / "config/vehicle.yaml"),
        ),
        DeclareLaunchArgument(
            "map",
            default_value=str(share / "maps/competition.yaml"),
        ),
        DeclareLaunchArgument(
            "route_file",
            default_value=str(share / "config/route.yaml"),
        ),
        DeclareLaunchArgument("laps", default_value="3"),
        DeclareLaunchArgument("use_laser_odometry", default_value="false"),
        DeclareLaunchArgument("localization", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("command_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("visual_enabled", default_value="false"),

        include("navigation.launch.py", {
            "preview": LaunchConfiguration("preview"),
            "vehicle_file": LaunchConfiguration("vehicle_file"),
            "map": LaunchConfiguration("map"),
            "localization": LaunchConfiguration("localization"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "use_laser_odometry": LaunchConfiguration("use_laser_odometry"),
            "navigation_command_topic": LaunchConfiguration("command_topic"),
        }),

        include("pharmacy.launch.py", {
            "route_file": LaunchConfiguration("route_file"),
            "laps": LaunchConfiguration("laps"),
            "vehicle_file": LaunchConfiguration("vehicle_file"),
            "visual_enabled": LaunchConfiguration("visual_enabled"),
            "command_topic": PythonExpression([
                "'/pharmacy/preview/cmd_vel' if '",
                LaunchConfiguration("preview"),
                "'.lower() == 'true' else '",
                LaunchConfiguration("command_topic"),
                "'",
            ]),
        }),
    ])
