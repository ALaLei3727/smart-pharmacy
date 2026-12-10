from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 雷达驱动在这里接入 ROS，扫描数据供定位和障碍物检测共用。
    return LaunchDescription([
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C98184682-if00",
        ),
        Node(
            package="lslidar_driver", executable="lslidar_driver_node",
            name="pharmacy_lidar", output="screen",
            parameters=[{
                "lidar_type": "X10", "lidar_model": "N10Plus",
                "serial_port": LaunchConfiguration("serial_port"),
                "frame_id": "laser", "laserscan_topic": "/scan",
                "publish_scan": True, "publish_multiecholaserscan": False,
                "use_high_precision": False, "N10Plus_hz": 10,
                "min_range": 0.15, "max_range": 50.0,
            }],
        ),
    ])
