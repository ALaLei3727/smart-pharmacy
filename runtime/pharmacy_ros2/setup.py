from setuptools import setup
from glob import glob
from os.path import isfile

package_name = "pharmacy_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.xml")
         + glob("config/r3plus_simulation.json")),
        ("share/" + package_name + "/maps", [path for path in glob("maps/*") if isfile(path)]),
        ("share/" + package_name + "/dreamview_frontend", glob("dreamview_frontend/*")),
        ("share/" + package_name + "/tools", glob("tools/*.sh")),
        ("share/" + package_name, ["start_pharmacy.sh"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "qr_task_node = pharmacy_ros2.qr_task_node:main",
            "task_state_node = pharmacy_ros2.task_state_node:main",
            "record_waypoint = pharmacy_ros2.record_waypoint:main",
            "voice_node = pharmacy_ros2.voice_node:main",
            "lab_ocr_node = pharmacy_ros2.lab_ocr_node:main",
            "c30d_driver_node = pharmacy_ros2.c30d_driver_node:main",
            "keyboard_teleop = pharmacy_ros2.keyboard_teleop:main",
            "dreamview = pharmacy_ros2.dreamview_node:main",
            "interface_check = pharmacy_ros2.interface_check:main",
        ],
    },
)
