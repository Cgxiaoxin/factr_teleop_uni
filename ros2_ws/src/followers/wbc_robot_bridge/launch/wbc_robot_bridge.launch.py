"""Standalone WBC bridge launch (without FACTR leaders)."""

import subprocess
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _sync_remote_clock(host: str, max_skew: str) -> None:
    try:
        script = (
            Path(get_package_prefix("teleop_bringup"))
            / "lib/teleop_bringup/sync_remote_clock.py"
        )
    except Exception:
        script = Path()
    if not script.is_file():
        print(
            "[wbc_robot_bridge] sync_remote_clock=true but teleop_bringup script missing; skip",
            flush=True,
        )
        return
    cmd = [
        sys.executable,
        str(script),
        "--host",
        host,
        "--max-skew",
        max_skew,
        "--warn-only",
    ]
    print(f"[wbc_robot_bridge] syncing remote clock via: {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, check=False)


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if arg("sync_remote_clock") == "true":
        _sync_remote_clock(arg("remote_clock_host"), arg("remote_clock_max_skew"))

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
        DeclareLaunchArgument("servoing_mode", default_value="impedance"),
        DeclareLaunchArgument("enable_gripper", default_value="true"),
        DeclareLaunchArgument(
            "sync_remote_clock",
            default_value="true",
            choices=["true", "false"],
            description="Align PC wall clock with follower host before starting bridge",
        ),
        DeclareLaunchArgument(
            "remote_clock_host",
            default_value="user@6.6.7.101",
            description="SSH target for follower/Thor clock sync",
        ),
        DeclareLaunchArgument(
            "remote_clock_max_skew",
            default_value="0.15",
            description="Max |local-remote| seconds before correcting remote clock",
        ),
        OpaqueFunction(function=_setup),
    ])
