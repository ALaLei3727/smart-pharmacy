from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression


def generate_launch_description():
    share = Path(get_package_share_directory("pharmacy_ros2"))
    def include(name, arguments=None):
        # 将总入口选定的配置传给各子启动文件，便于单独排查对应模块。
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / name)),
            launch_arguments=(arguments or {}).items(),
        )
    return LaunchDescription([
        DeclareLaunchArgument("preview", default_value="true"),
        DeclareLaunchArgument("vehicle_file", default_value=str(share / "config/vehicle.yaml")),
        DeclareLaunchArgument("map", default_value=str(share / "maps/competition.yaml")),
        DeclareLaunchArgument("route_file", default_value=str(share / "config/route.yaml")),
        DeclareLaunchArgument("laps", default_value="3"),
        DeclareLaunchArgument("chassis_enabled", default_value="false"),
        DeclareLaunchArgument(
            "chassis_port",
            default_value="/dev/ttyACM0",
        ),
        DeclareLaunchArgument("chassis_baud", default_value="115200"),
        DeclareLaunchArgument("chassis_max_speed", default_value=""),
        DeclareLaunchArgument("chassis_max_angular_speed", default_value=""),
        DeclareLaunchArgument("feedback_required", default_value="true"),
        # Keep the new estimator opt-in until the lifted-wheel discrepancy
        # has been checked against observed physical body movement.
        DeclareLaunchArgument("use_laser_odometry", default_value="false"),
        include("c30d.launch.py", {
            "vehicle_file": LaunchConfiguration("vehicle_file"),
            "chassis_enabled": LaunchConfiguration("chassis_enabled"),
            "chassis_port": LaunchConfiguration("chassis_port"),
            "chassis_baud": LaunchConfiguration("chassis_baud"),
            "chassis_max_speed": LaunchConfiguration("chassis_max_speed"),
            "chassis_max_angular_speed": LaunchConfiguration("chassis_max_angular_speed"),
            "feedback_required": LaunchConfiguration("feedback_required"),
            "use_laser_odometry": LaunchConfiguration("use_laser_odometry"),
        }),
        include("lidar.launch.py"),
        include("navigation.launch.py", {
            "preview": LaunchConfiguration("preview"),
            "vehicle_file": LaunchConfiguration("vehicle_file"),
            "map": LaunchConfiguration("map"),
            "use_laser_odometry": LaunchConfiguration("use_laser_odometry"),
        }),
        include("pharmacy.launch.py", {
            "route_file": LaunchConfiguration("route_file"),
            "laps": LaunchConfiguration("laps"),
            "vehicle_file": LaunchConfiguration("vehicle_file"),
            "command_topic": PythonExpression([
                "'/pharmacy/preview/cmd_vel' if '",
                LaunchConfiguration("preview"), "'.lower() == 'true' else '/cmd_vel'",
            ]),
        }),
    ])
