"""Starts the guard. Send the navigation to cmd_vel and connect the motors to cmd_vel_safe."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("brake_guard_ros")) / "config" / "robot.yaml"
    return LaunchDescription([Node(package="brake_guard_ros", executable="brake_guard", name="brake_guard",
                                   parameters=[str(config)], output="screen")])
