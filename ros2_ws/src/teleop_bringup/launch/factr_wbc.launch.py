"""Compose FACTR M6 leaders with the WBC follower bridge; no robot auto-discovery."""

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


def _sync_remote_clock(host: str, max_skew: str) -> None:
    """Best-effort wall-clock align with follower host before starting nodes."""
    script = Path(get_package_prefix("teleop_bringup")) / "lib/teleop_bringup/sync_remote_clock.py"
    if not script.is_file():
        # Source-tree / unset install fallback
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
    print(f"[factr_wbc] syncing remote clock via: {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, check=False)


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
    if arg("sync_remote_clock") == "true":
        _sync_remote_clock(arg("remote_clock_host"), arg("remote_clock_max_skew"))

    if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        actions.append(
            SetEnvironmentVariable(
                "FASTRTPS_DEFAULT_PROFILES_FILE",
                str(share / "config/fastrtps_teleop.xml"),
            )
        )

    hitl_enable = arg("hitl_enable") == "true"
    bridge_params = {
        "connect_on_startup": arg("connect_on_startup") == "true",
        "servoing_mode": arg("servoing_mode"),
        "enable_gripper": arg("enable_gripper") == "true",
        "rt_group": arg("rt_group"),
    }
    if hitl_enable:
        bridge_params["auto_switch_control_mode"] = False

    actions.append(
        Node(
            package="wbc_robot_bridge",
            executable="wbc_robot_bridge",
            name="wbc_robot_bridge",
            parameters=[
                str(bridge_share / "config/wbc_robot_bridge.yaml"),
                str(pairing),
                bridge_params,
            ],
            output="screen",
        )
    )
    for side, config in configs:
        # HITL off: leader writes bridge topics directly.
        # HITL on: leader → /skye/teleop_* → arbiter → /leader/*/command(_gripper).
        if hitl_enable:
            joint_control_topic = f"/skye/teleop_action_{side}"
            gripper_topic = f"/skye/teleop_gripper_{side}"
        else:
            joint_control_topic = f"/leader/{side}/command"
            gripper_topic = f"/leader/{side}/gripper_command"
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
                    ("/joint_control", joint_control_topic),
                    ("/joint_move", f"/{side}_joint_move"),
                    ("/leader_arm/current_state", f"/{side}_leader_arm/current_state"),
                    (
                        "/leader_arm/target_joint_state",
                        f"/{side}_leader_arm/target_joint_state",
                    ),
                    ("/gripper/ctrl", gripper_topic),
                ],
                output="screen",
            )
        )
    if hitl_enable:
        print(
            "[factr_wbc] hitl_enable=true: leader commands remapped to "
            "/skye/teleop_action_{side} and /skye/teleop_gripper_{side}. "
            "Also launch hitl_dagger (see docs/Dagger/运控wbc_hitl.md).",
            flush=True,
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "leader_device",
            default_value="thor",
            choices=["thor", "orin"],
            description="Physical FACTR leader device",
        ),
        DeclareLaunchArgument(
            "side", default_value="dual", choices=["left", "right", "dual"]
        ),
        DeclareLaunchArgument(
            "connect_on_startup", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument("servoing_mode", default_value="impedance"),
        DeclareLaunchArgument("rt_group", default_value="AB"),
        DeclareLaunchArgument(
            "enable_gripper", default_value="true", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "hitl_enable",
            default_value="false",
            choices=["true", "false"],
            description=(
                "HITL DAgger wiring: remap FACTR /joint_control and /gripper/ctrl "
                "to /skye/teleop_action_{side} and /skye/teleop_gripper_{side} so "
                "control_arbiter is the sole writer into /leader/*/command. "
                "Does not start hitl_dagger; launch that separately."
            ),
        ),
        DeclareLaunchArgument(
            "pairing_config",
            default_value="",
            description="Mapping override; empty selects thor/b_wbc_thor.yaml",
        ),
        DeclareLaunchArgument("left_config", default_value=""),
        DeclareLaunchArgument("right_config", default_value=""),
        DeclareLaunchArgument(
            "sync_diagnostics", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument("temperature_publish_rate_hz", default_value="1.0"),
        DeclareLaunchArgument(
            "sync_remote_clock",
            default_value="true",
            choices=["true", "false"],
            description="Align PC wall clock with follower host before starting nodes",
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
