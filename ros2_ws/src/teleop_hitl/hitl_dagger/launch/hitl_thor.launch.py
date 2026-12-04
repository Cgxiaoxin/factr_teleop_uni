"""Thor-side HITL stack: arbiter + bridge + policy client + ZMQ server.

Does **not** start pnc or cameras. Expect ``pnc_gento_thor bringup`` already
active; start cameras manually (``camera_topic_check`` only WARNs).
"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_robot_profile() -> str:
    env = os.environ.get("ROBOT_PROFILE", os.environ.get("MARVIN_PROFILE", "")).strip().lower()
    if env in ("thor", "orin"):
        return env
    return "thor"


def _default_inference_endpoint() -> str:
    return os.environ.get("INFERENCE_ENDPOINT", "tcp://192.168.201.253:5557")


def _dds_profile_actions():
    if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        return []
    for pkg in ("teleop_bringup",):
        try:
            path = os.path.join(
                get_package_share_directory(pkg), "config", "fastrtps_teleop.xml"
            )
        except PackageNotFoundError:
            continue
        if os.path.isfile(path):
            return [SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", path)]
    return []


def _setup(context, *args, **kwargs):
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context).strip()

    robot_profile = arg("robot_profile").lower()
    if robot_profile not in ("thor", "orin"):
        raise RuntimeError(f"robot_profile must be thor|orin, got {robot_profile!r}")

    bringup_share = Path(get_package_share_directory("teleop_bringup"))
    bridge_share = Path(get_package_share_directory("wbc_robot_bridge"))
    device = arg("leader_device") or "device_a"
    pairing = Path(
        arg("pairing_config")
        or bringup_share / "config/factr_wbc" / f"{device}_wbc_{robot_profile}.yaml"
    )
    if not pairing.is_file():
        # Fallback: thor pairing is the calibrated default in-tree.
        pairing = bringup_share / "config/factr_wbc" / f"{device}_wbc_thor.yaml"
    if not pairing.is_file():
        raise RuntimeError(f"pairing_config not found: {pairing}")

    actions = []

    if arg("enable_bridge") == "true":
        actions.append(
            Node(
                package="wbc_robot_bridge",
                executable="wbc_robot_bridge",
                name="wbc_robot_bridge",
                parameters=[
                    str(bridge_share / "config/wbc_robot_bridge.yaml"),
                    str(pairing),
                    {
                        "connect_on_startup": arg("connect_on_startup") == "true",
                        "servoing_mode": arg("servoing_mode"),
                        "enable_gripper": arg("enable_gripper") == "true",
                        "rt_group": arg("rt_group"),
                        "auto_switch_control_mode": False,
                    },
                ],
                output="screen",
            )
        )

    hitl_share = Path(get_package_share_directory("hitl_dagger"))
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(hitl_share / "launch/hitl_dagger.launch.py")
            ),
            launch_arguments={
                "robot_profile": robot_profile,
                "gripper_invert_on_driver": arg("gripper_invert_on_driver"),
                "enable_recorder": arg("enable_recorder"),
                "recorder_output_dir": arg("recorder_output_dir"),
                "recorder_storage_id": arg("recorder_storage_id"),
            }.items(),
        )
    )

    if arg("enable_policy_client") == "true":
        policy_share = Path(get_package_share_directory("policy_mpc_client"))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(policy_share / "launch/policy_mpc_client.launch.py")
                ),
                launch_arguments={
                    "inference_endpoint": arg("inference_endpoint"),
                    "skip_cameras": arg("skip_cameras"),
                    "task": arg("task"),
                }.items(),
            )
        )

    if arg("enable_zmq_server") == "true":
        actions.append(
            Node(
                package="teleop_zmq_gateway",
                executable="teleop_zmq_server",
                name="teleop_zmq_server",
                output="screen",
                parameters=[{"zmq_bind": arg("zmq_bind")}],
            )
        )

    if arg("enable_camera_check") == "true":
        actions.append(
            Node(
                package="teleop_zmq_gateway",
                executable="camera_topic_check",
                name="camera_topic_check",
                output="screen",
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        _dds_profile_actions()
        + [
            DeclareLaunchArgument("robot_profile", default_value=_default_robot_profile()),
            DeclareLaunchArgument("leader_device", default_value="device_a"),
            DeclareLaunchArgument("pairing_config", default_value=""),
            DeclareLaunchArgument(
                "inference_endpoint", default_value=_default_inference_endpoint()
            ),
            DeclareLaunchArgument("zmq_bind", default_value="tcp://0.0.0.0:5600"),
            DeclareLaunchArgument("connect_on_startup", default_value="true"),
            DeclareLaunchArgument("servoing_mode", default_value="impedance"),
            DeclareLaunchArgument("rt_group", default_value="AB"),
            DeclareLaunchArgument("enable_gripper", default_value="true"),
            DeclareLaunchArgument("gripper_invert_on_driver", default_value="true"),
            DeclareLaunchArgument("enable_bridge", default_value="true"),
            DeclareLaunchArgument("enable_policy_client", default_value="true"),
            DeclareLaunchArgument("enable_zmq_server", default_value="true"),
            DeclareLaunchArgument("enable_camera_check", default_value="true"),
            DeclareLaunchArgument("skip_cameras", default_value="false"),
            DeclareLaunchArgument(
                "task",
                default_value=(
                    "If any non-circular plates are standing upright, first pull them down. "
                    "Then unload all 10 plates from the dish rack and stack them on the table "
                    "using the right hand."
                ),
                description="Policy observation task string (must match 5090 / wired TASK)",
            ),
            DeclareLaunchArgument("enable_recorder", default_value="false"),
            DeclareLaunchArgument("recorder_output_dir", default_value="/tmp/hitl_bags"),
            DeclareLaunchArgument("recorder_storage_id", default_value="mcap"),
            OpaqueFunction(function=_setup),
        ]
    )
