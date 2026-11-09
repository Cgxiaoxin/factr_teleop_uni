from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    share = Path(get_package_share_directory("skye_robot_driver"))
    return [Node(package="skye_robot_driver", executable="skye_robot_driver", name="skye_robot_driver",
                 parameters=[str(share / "config/skye_robot.yaml"),
                             str(share / "config/profiles" / (arg("hardware_profile") + ".yaml")),
                             {"robot_ip": arg("robot_ip"),
                              "connect_on_startup": arg("connect_on_startup") == "true",
                              "enable_gripper": arg("enable_gripper") == "true"}], output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hardware_profile", default_value="thor", choices=["thor", "orin"]),
        DeclareLaunchArgument("robot_ip", default_value="127.0.0.1"),
        DeclareLaunchArgument("connect_on_startup", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("enable_gripper", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=_setup),
    ])
