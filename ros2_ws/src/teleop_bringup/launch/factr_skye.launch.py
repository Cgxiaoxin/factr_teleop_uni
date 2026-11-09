"""Compose the existing FACTR M6 leader and Skye follower; no robot auto-discovery."""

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
    profile = arg("follower_profile")
    sides = ("left", "right") if arg("side") == "dual" else (arg("side"),)
    leader_share = Path(get_package_share_directory("factr_leader"))
    driver_share = Path(get_package_share_directory("skye_robot_driver"))
    share = Path(get_package_share_directory("teleop_bringup"))
    pairing = Path(arg("pairing_config") or share / "config/factr_skye" /
                   f"{device}_skye_{profile}.yaml")
    if not pairing.is_file():
        raise ValueError(
            f"Pairing configuration not found for {device} + {profile}: {pairing}. "
            "Set pairing_config to the calibrated mapping for this combination.")
    pairing_data = yaml.safe_load(pairing.read_text())
    if not isinstance(pairing_data, dict) or "skye_robot_driver" not in pairing_data:
        raise ValueError("pairing_config requires skye_robot_driver parameters")

    # Validate every requested leader before returning any executable action.
    configs = []
    for side in sides:
        config = Path(arg(f"{side}_config") or leader_share / "config" /
                      device / f"grav_comp_m6_{side}.yaml")
        if not config.is_absolute():
            config = leader_share / config
        load_config(config, require_runtime=True)
        sync = pairing_data[f"factr_leader_{side}"]["ros__parameters"]
        calibration = JointMapping(sync["sync_joint_order"], sync["sync_joint_signs"], sync["sync_joint_offsets"])
        if len(calibration.order) != 7:
            raise ValueError("FACTR M6 synchronization requires seven joints")
        configs.append((side, str(config)))

    actions = []
    if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        actions.append(SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(share / "config/fastrtps_teleop.xml")))

    remaps = [("/joint_states", "/follower/joint_states"), ("/robot_state", "/follower/robot_state")]
    for side in ("left", "right"):
        remaps.extend([
            (f"/{side}_joint_states", f"/follower/{side}/joint_states"),
            (f"/{side}_joint_control", f"/leader/{side}/command"),
            (f"/{side}_joint_control_abs", f"/follower/{side}/command_absolute"),
            (f"/{side}_teleop_gripper/ctrl", f"/leader/{side}/gripper_command"),
            (f"/{side}_joint_action_applied", f"/follower/{side}/action_applied"),
            (f"/{side}_joint_external_torque", f"/follower/{side}/external_torque"),
            (f"/{side}_flange_wrench", f"/follower/{side}/flange_wrench"),
            (f"/{side}_gripper_action_applied", f"/follower/{side}/gripper_action_applied"),
        ])
    for service in ("set_mode", "set_motion_rates", "hold_current", "stop_motion", "emergency_stop"):
        remaps.append((f"/{service}", f"/follower/{service}"))
    actions.append(Node(
        package="skye_robot_driver", executable="skye_robot_driver", name="skye_robot_driver",
        parameters=[str(driver_share / "config/skye_robot.yaml"),
                    str(driver_share / "config/profiles" / f"{profile}.yaml"), str(pairing),
                    {"robot_ip": arg("robot_ip"), "connect_on_startup": arg("connect_on_startup") == "true",
                     "enable_gripper": arg("enable_gripper") == "true"}],
        remappings=remaps, output="screen"))
    for side, config in configs:
        actions.append(Node(
            package="factr_leader", executable="factr_leader_driver", name=f"factr_leader_{side}",
            arguments=["--side", side], parameters=[str(pairing), {
                "config_path": config, "sync_diagnostics": arg("sync_diagnostics") == "true",
                "temperature_publish_rate_hz": float(arg("temperature_publish_rate_hz"))}],
            remappings=[
                ("/joint_state", f"/follower/{side}/joint_states"),
                ("/joint_control", f"/leader/{side}/command"),
                ("/joint_move", f"/{side}_joint_move"),
                ("/leader_arm/current_state", f"/{side}_leader_arm/current_state"),
                ("/leader_arm/target_joint_state", f"/{side}_leader_arm/target_joint_state"),
                ("/gripper/ctrl", f"/leader/{side}/gripper_command"),
            ], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("leader_device", default_value="device_a", choices=["device_a", "device_b"],
                              description="Physical FACTR leader device"),
        DeclareLaunchArgument("follower_profile", default_value="thor", choices=["thor", "orin"],
                              description="Skye follower controller configuration"),
        DeclareLaunchArgument("side", default_value="dual", choices=["left", "right", "dual"]),
        DeclareLaunchArgument("robot_ip", default_value="127.0.0.1"),
        DeclareLaunchArgument("connect_on_startup", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("enable_gripper", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("pairing_config", default_value="",
                              description="Mapping override; empty selects the leader/follower combination file"),
        DeclareLaunchArgument("left_config", default_value=""),
        DeclareLaunchArgument("right_config", default_value=""),
        DeclareLaunchArgument("sync_diagnostics", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("temperature_publish_rate_hz", default_value="1.0"),
        OpaqueFunction(function=_setup),
    ])
