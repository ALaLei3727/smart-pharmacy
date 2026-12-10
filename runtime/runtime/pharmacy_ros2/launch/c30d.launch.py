"""Configure the optional C30D serial driver from the selected vehicle profile."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def configure(context):
    vehicle = yaml.safe_load(Path(LaunchConfiguration("vehicle_file").perform(context)).read_text())
    laser_odometry = LaunchConfiguration("use_laser_odometry").perform(context).lower() == "true"
    def limit(argument, key):
        # 将启动参数与车型配置对应起来，在驱动启动前确定底盘采用的限制值。
        value = LaunchConfiguration(argument).perform(context)
        return float(value) if value else float(vehicle[key])
    return [Node(
        package="pharmacy_ros2", executable="c30d_driver_node", name="c30d_chassis",
        output="screen", condition=IfCondition(LaunchConfiguration("chassis_enabled")),
        remappings=[("/cmd_vel", LaunchConfiguration("chassis_command_topic"))],
        parameters=[{
            "port": LaunchConfiguration("chassis_port"),
            "baud": ParameterValue(LaunchConfiguration("chassis_baud"), value_type=int),
            "max_linear_speed": limit("chassis_max_speed", "max_speed"),
            "max_reverse_speed": float(vehicle.get("max_reverse_speed", .15)),
            "max_angular_speed": limit("chassis_max_angular_speed", "max_angular_speed"),
            "steering_gain": float(vehicle.get("steering_gain", 1.0)),
            "curvature_feedback_gain": float(vehicle.get("curvature_feedback_gain", 0.)),
            **{key: float(vehicle.get(key, default)) for key, default in (
                ("steering_response_left", 1.), ("steering_response_right", 1.),
                ("steering_deadband", 0.))},
            "steering_gain_at_max_speed": float(
                vehicle.get("steering_gain_at_max_speed",
                            vehicle.get("steering_gain", 1.0))),
            "steering_gain_speed_reference": float(
                vehicle.get("steering_gain_speed_reference",
                            vehicle.get("max_speed", 0.45))),
            "feedback_required": ParameterValue(LaunchConfiguration("feedback_required"), value_type=bool),
            "publish_tf": not laser_odometry,
            "wheel_odometry_scale": float(vehicle.get("wheel_odometry_scale", 1.0)),
            "require_laser_odometry": laser_odometry,
            "odom_topic": "/wheel/odom" if laser_odometry else "/odom",
            "linear_slew_rate": float(vehicle["linear_acceleration"]),
            "linear_deceleration": float(vehicle.get(
                "linear_deceleration", vehicle["linear_acceleration"])),
            # Firmware converts serial yaw rate into Ackermann steering.
            "angular_slew_rate": 3.0,
            "invert_linear": True,
            "minimum_turning_radius": float(vehicle["minimum_turning_radius"]),
            "max_turn_speed": float(vehicle.get("max_turn_speed", 0.20)),
            "max_lateral_acceleration": float(vehicle.get("max_lateral_acceleration", 0.10)),
            "curvature_slew_rate": float(vehicle.get("curvature_slew_rate", 8.0)),
            "use_gyro_heading": bool(vehicle.get("use_gyro_heading", False)),
            "gyro_sign": float(vehicle.get("gyro_sign", 1.0)),
            "rear_track": float(vehicle.get("rear_track", .162)),
            "min_inner_wheel_speed": float(vehicle.get("min_inner_wheel_speed", 0.)),
            "wheelbase": float(vehicle.get("wheelbase", .144)),
            "max_steering_angle": float(vehicle.get(
                "max_steering_angle", 0.6108652382)),
            "reverse_steering_sign": float(
                vehicle.get("reverse_steering_sign", 1.0)),
            "direct_steering_angle_mode": False,
        }],
    )]


def generate_launch_description():
    share = Path(get_package_share_directory("pharmacy_ros2"))
    return LaunchDescription([
        DeclareLaunchArgument("vehicle_file", default_value=str(share / "config/vehicle.yaml")),
        DeclareLaunchArgument("chassis_enabled", default_value="false"),
        DeclareLaunchArgument("chassis_command_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument(
            "chassis_port",
            default_value="/dev/ttyACM0",
        ),
        DeclareLaunchArgument("chassis_baud", default_value="115200"),
        DeclareLaunchArgument("chassis_max_speed", default_value=""),
        DeclareLaunchArgument("chassis_max_angular_speed", default_value=""),
        DeclareLaunchArgument("feedback_required", default_value="true"),
        DeclareLaunchArgument("use_laser_odometry", default_value="false"),
        OpaqueFunction(function=configure),
    ])
