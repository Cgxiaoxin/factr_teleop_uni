"""PC-side FACTR leaders + ZMQ client (no bridge / arbiter)."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from factr_leader.config import load_config
from teleop_mapping import JointMapping
import yaml


def _default_thor_zmq() -> str:
    return os.environ.get("TELEOP_ZMQ_ENDPOINT", "tcp://6.6.7.101:5600")


def _sync_remote_clock(host: str, max_skew: str) -> None:
    script = Path(get_package_prefix("teleop_bringup")) / "lib/teleop_bringup/sync_remote_clock.py"
    if not script.is_file():
        script = Path(__file__).resolve().parents[1] / "scripts/sync_remote_clock.py"
    cmd = [
        sys.executable,
        str(script),
        "--host",
        host,
        "--max-skew",
        max_skew,
        "--warn-only",
    ]
    if os.environ.get("ROBOT_PROFILE"):
        cmd += ["--label", os.environ["ROBOT_PROFILE"]]
    print(f"[factr_leader_zmq] syncing remote clock via: {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, check=False)


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    device = arg("leader_device")
    sides = ("left", "right") if arg("side") == "dual" else (arg("side"),)
    leader_share = Path(get_package_share_directory("factr_leader"))
    share = Path(get_package_share_directory("teleop_bringup"))
    pairing = Path(
        arg("pairing_config")
        or share / "config/factr_wbc" / f"{device}_wbc_thor.yaml"
    )
    if not pairing.is_file():
        raise ValueError(
            f"Pairing configuration not found for {device}: {pairing}. "
            "Set pairing_config for this leader device."
        )
    pairing_data = yaml.safe_load(pairing.read_text())
    if not isinstance(pairing_data, dict):
        raise ValueError("pairing_config must be a YAML mapping")

    configs = []
    for side in sides:
        config = Path(
            arg(f"{side}_config")
            or leader_share / "config" / device / f"grav_comp_m6_{side}.yaml"
        )
        if not config.is_absolute():
            config = leader_share / config
        load_config(config, require_runtime=True)
        key = f"factr_leader_{side}"
        if key not in pairing_data:
            raise ValueError(f"pairing_config missing {key}")
        sync = pairing_data[key]["ros__parameters"]
        calibration = JointMapping(
            sync["sync_joint_order"], sync["sync_joint_signs"], sync["sync_joint_offsets"]
        )
        if len(calibration.order) != 7:
            raise ValueError("FACTR M6 synchronization requires seven joints")
        configs.append((side, str(config)))

    actions = []
    if arg("sync_remote_clock") == "true":
        _sync_remote_clock(arg("remote_clock_host"), arg("remote_clock_max_skew"))

    # PC leaders + zmq_client only need localhost DDS. Thor Jazzy otherwise
    # leaks /follower/*/joint_states (and /mode/*) onto the LAN; Humble then
    # hits "sequence size exceeds remaining buffer" / stale stamps / dual pubs.
    #
    # Force both ROS_LOCALHOST_ONLY and a FastDDS profile with
    # interfaceWhiteList=127.0.0.1. Custom UDPv4 without whitelist defeats
    # ROS_LOCALHOST_ONLY (env often has LOCALHOST=0 from ROS setup).
    # Isolate PC DDS from Thor: domain split is the reliable barrier.
    # ROS_LOCALHOST_ONLY + FastDDS whitelist alone still leaked Thor on this LAN
    # (custom UDP profile / discovery quirks), so CLI on domain 0 saw Thor while
    # nodes were hard to inspect. Default pc_ros_domain_id=20 ≠ Thor's 0.
    localhost_only = arg("ros_localhost_only") == "true"
    pc_domain = arg("pc_ros_domain_id").strip()
    if localhost_only:
        actions.append(SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"))
        if pc_domain:
            actions.append(SetEnvironmentVariable("ROS_DOMAIN_ID", pc_domain))
        actions.append(
            SetEnvironmentVariable(
                "FASTRTPS_DEFAULT_PROFILES_FILE",
                str(share / "config/fastrtps_teleop_localhost.xml"),
            )
        )
    else:
        actions.append(SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "0"))
        if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
            actions.append(
                SetEnvironmentVariable(
                    "FASTRTPS_DEFAULT_PROFILES_FILE",
                    str(share / "config/fastrtps_teleop.xml"),
                )
            )

    # Private PC topic name so Thor's /follower/* never collides with leaders.
    follower_prefix = "/pc_follower" if localhost_only else "/follower"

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
                    ("/joint_state", f"{follower_prefix}/{side}/joint_states"),
                    ("/joint_control", f"/skye/teleop_action_{side}"),
                    ("/joint_move", f"/{side}_joint_move"),
                    ("/leader_arm/current_state", f"/{side}_leader_arm/current_state"),
                    (
                        "/leader_arm/target_joint_state",
                        f"/{side}_leader_arm/target_joint_state",
                    ),
                    ("/gripper/ctrl", f"/skye/teleop_gripper_{side}"),
                ],
                output="screen",
            )
        )

    actions.append(
        Node(
            package="teleop_zmq_gateway",
            executable="teleop_zmq_client",
            name="teleop_zmq_client",
            output="screen",
            parameters=[
                {
                    "thor_zmq": arg("thor_zmq"),
                    "follower_topic_prefix": follower_prefix,
                    "sides": list(sides),
                }
            ],
        )
    )
    print(
        "[factr_leader_zmq] leaders + ZMQ client only "
        f"(thor_zmq={arg('thor_zmq')}; sides={list(sides)}; "
        f"localhost_dds={localhost_only}; "
        f"ros_domain={pc_domain or 'inherit'}; "
        f"follower_prefix={follower_prefix}); no bridge/arbiter on PC.",
        flush=True,
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "leader_device",
                default_value="thor",
                choices=["thor", "orin"],
            ),
            DeclareLaunchArgument(
                "side",
                default_value="right",
                choices=["left", "right", "dual"],
                description=(
                    "Which FACTR leader(s) to start. Use right for single-arm "
                    "HITL when left is unused; dual only when both leaders run."
                ),
            ),
            DeclareLaunchArgument("thor_zmq", default_value=_default_thor_zmq()),
            DeclareLaunchArgument("pairing_config", default_value=""),
            DeclareLaunchArgument("left_config", default_value=""),
            DeclareLaunchArgument("right_config", default_value=""),
            DeclareLaunchArgument("sync_diagnostics", default_value="true"),
            DeclareLaunchArgument("temperature_publish_rate_hz", default_value="1.0"),
            DeclareLaunchArgument("sync_remote_clock", default_value="true"),
            DeclareLaunchArgument("remote_clock_host", default_value="user@6.6.7.101"),
            DeclareLaunchArgument("remote_clock_max_skew", default_value="0.15"),
            DeclareLaunchArgument(
                "ros_localhost_only",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Isolate PC DDS (domain + localhost FastDDS + /pc_follower) "
                    "so Thor Jazzy cannot collide with ZMQ-republished state."
                ),
            ),
            DeclareLaunchArgument(
                "pc_ros_domain_id",
                default_value="20",
                description=(
                    "ROS_DOMAIN_ID for PC leaders+zmq_client when "
                    "ros_localhost_only:=true. Must differ from Thor (usually 0). "
                    "Empty string = do not override domain."
                ),
            ),
            OpaqueFunction(function=_setup),
        ]
    )
