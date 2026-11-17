"""Compose FACTR M6 leaders with the WBC follower bridge; no robot auto-discovery."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from factr_leader.config import load_config
from teleop_mapping import JointMapping
import yaml


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    device = arg("leader_device")
    sides = ("left", "right") if arg("side") == "dual" else (arg("side"),)
    leader_share = Path(get_package_share_directory("factr_leader"))
    bridge_share = Path(get_package_share_directory("wbc_robot_bridge"))
    share = Path(get_package_share_directory("teleop_bringup"))
    pairing = Path(
        arg("pairing_config")
        or share / "config/factr_wbc" / f"{device}_wbc_thor.yaml"
    )
    if not pairing.is_file():
        raise ValueError(
            f"Pairing configuration not found for {device} + wbc/thor: {pairing}. "
            "Set pairing_config to the calibrated mapping for this combination."
        )
    pairing_data = yaml.safe_load(pairing.read_text())
    if not isinstance(pairing_data, dict) or "wbc_robot_bridge" not in pairing_data:
        raise ValueError("pairing_config requires wbc_robot_bridge parameters")

    configs = []
    for side in sides:
        config = Path(
            arg(f"{side}_config")
            or leader_share / "config" / device / f"grav_comp_m6_{side}.yaml"
        )
        if not config.is_absolute():
            config = leader_share / config
        load_config(config, require_runtime=True)
        sync = pairing_data[f"factr_leader_{side}"]["ros__parameters"]
        calibration = JointMapping(
            sync["sync_joint_order"], sync["sync_joint_signs"], sync["sync_joint_offsets"]
        )
        if len(calibration.order) != 7:
            raise ValueError("FACTR M6 synchronization requires seven joints")
        configs.append((side, str(config)))

    actions = []
    if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        actions.append(
            SetEnvironmentVariable(
                "FASTRTPS_DEFAULT_PROFILES_FILE",
                str(share / "config/fastrtps_teleop.xml"),
            )
        )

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
                },
            ],
            output="screen",
        )
    )
    for side, config in configs:
        actions.append(
            Node(
                package="factr_leader",
                executable="factr_leader_driver",
                name=f"factr_leader_{side}",
                arguments=["--side", side],
                parameters=[
                    str(pairing),
                    {
                        "config_path": config,
                        "sync_diagnostics": arg("sync_diagnostics") == "true",
                        "temperature_publish_rate_hz": float(
                            arg("temperature_publish_rate_hz")
                        ),
                    },
                ],
                remappings=[
                    ("/joint_state", f"/follower/{side}/joint_states"),
                    ("/joint_control", f"/leader/{side}/command"),
                    ("/joint_move", f"/{side}_joint_move"),
                    ("/leader_arm/current_state", f"/{side}_leader_arm/current_state"),
                    (
                        "/leader_arm/target_joint_state",
                        f"/{side}_leader_arm/target_joint_state",
                    ),
                    ("/gripper/ctrl", f"/leader/{side}/gripper_command"),
                ],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "leader_device",
            default_value="device_a",
            choices=["device_a", "device_b"],
            description="Physical FACTR leader device",
        ),
        DeclareLaunchArgument(
            "side", default_value="dual", choices=["left", "right", "dual"]
        ),
        DeclareLaunchArgument(
            "connect_on_startup", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument("servoing_mode", default_value="position"),
        DeclareLaunchArgument("rt_group", default_value="AB"),
        DeclareLaunchArgument(
            "enable_gripper", default_value="true", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "pairing_config",
            default_value="",
            description="Mapping override; empty selects device_a/b_wbc_thor.yaml",
        ),
        DeclareLaunchArgument("left_config", default_value=""),
        DeclareLaunchArgument("right_config", default_value=""),
        DeclareLaunchArgument(
            "sync_diagnostics", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument("temperature_publish_rate_hz", default_value="1.0"),
        OpaqueFunction(function=_setup),
    ])
