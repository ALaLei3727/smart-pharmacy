import os
from pharmacy_ros2.module_settings import VISUAL

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def camera_node(context):
    # 设备名、分辨率和编码决定识别节点收到的图像源。
    device = os.path.realpath(LaunchConfiguration("camera_device").perform(context))
    return [Node(
        package="v4l2_camera", executable="v4l2_camera_node",
        name="pharmacy_camera", output="screen",
        parameters=[{
            "video_device": device,
            **{key: VISUAL[key] for key in (
                "image_size", "pixel_format", "output_encoding", "camera_frame_id"
            )},
        }],
        remappings=[("image_raw", LaunchConfiguration("image_topic"))],
    )]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "image_topic", default_value=VISUAL["image_topic"],
                description="ROS image topic used by the QR node",
            ),
            DeclareLaunchArgument(
                "camera_device",
                default_value=VISUAL["camera_device"],
            ),
            DeclareLaunchArgument(
                "route_file",
                default_value="",
            ),
            DeclareLaunchArgument("laps", default_value="3"),
            DeclareLaunchArgument("voice_enabled", default_value="true"),
            DeclareLaunchArgument("visual_enabled", default_value="true"),
            DeclareLaunchArgument("command_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("vehicle_file", default_value=""),
            OpaqueFunction(
                function=camera_node,
                condition=IfCondition(LaunchConfiguration("visual_enabled")),
            ),
            Node(
                package="pharmacy_ros2",
                executable="qr_task_node",
                name="pharmacy_qr_task",
                output="screen",
                condition=IfCondition(LaunchConfiguration("visual_enabled")),
                parameters=[{"image_topic": LaunchConfiguration("image_topic")}],
            ),
            Node(
                package="pharmacy_ros2",
                executable="task_state_node",
                name="pharmacy_task_state",
                output="screen",
                parameters=[{
                    "route_file": LaunchConfiguration("route_file"),
                    "laps": ParameterValue(LaunchConfiguration("laps"), value_type=int),
                    "qr1_timeout": 5.0,
                    "command_topic": LaunchConfiguration("command_topic"),
                    "vehicle_file": LaunchConfiguration("vehicle_file"),
                }],
            ),
            Node(
                package="pharmacy_ros2",
                executable="lab_ocr_node",
                output="screen",
                condition=IfCondition(LaunchConfiguration("visual_enabled")),
                parameters=[{"image_topic": LaunchConfiguration("image_topic")}],
            ),
            Node(
                package="pharmacy_ros2",
                executable="voice_node",
                name="pharmacy_voice",
                output="screen",
                parameters=[{
                    "enabled": ParameterValue(LaunchConfiguration("voice_enabled"), value_type=bool),
                }],
            ),
        ]
    )
