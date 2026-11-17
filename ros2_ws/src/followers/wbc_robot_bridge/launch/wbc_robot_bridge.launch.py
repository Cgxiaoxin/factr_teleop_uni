"""Standalone WBC bridge launch (without FACTR leaders)."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory("wbc_robot_bridge"))
    return [
        Node(
            package="wbc_robot_bridge",
            executable="wbc_robot_bridge",
            name="wbc_robot_bridge",
            parameters=[
                str(share / "config/wbc_robot_bridge.yaml"),
                {
                    "connect_on_startup": arg("connect_on_startup") == "true",
                    "servoing_mode": arg("servoing_mode"),
                    "enable_gripper": arg("enable_gripper") == "true",
                },
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("connect_on_startup", default_value="false"),
        DeclareLaunchArgument("servoing_mode", default_value="position"),
        DeclareLaunchArgument("enable_gripper", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
