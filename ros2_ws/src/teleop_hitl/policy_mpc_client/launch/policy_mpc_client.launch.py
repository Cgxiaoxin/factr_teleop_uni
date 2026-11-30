"""Thor policy MPC client — does not spawn native WBC (pnc_gento_thor owns it)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _client_argv(context) -> list[str]:
    pkg_share = get_package_share_directory("policy_mpc_client")
    config_path = os.path.join(pkg_share, "config", "default.yaml")
    skip_cameras = LaunchConfiguration("skip_cameras").perform(context).strip().lower() in (
        "1",
        "true",
        "yes",
    )
    argv = [
        "--config",
        config_path,
        "--server",
        LaunchConfiguration("inference_endpoint").perform(context),
        "--rtc-max-prefix",
        LaunchConfiguration("rtc_max_prefix").perform(context),
        "--rtc-action-horizon",
        LaunchConfiguration("rtc_action_horizon").perform(context),
        "--action-hz",
        LaunchConfiguration("action_hz").perform(context),
        "--log-level",
        LaunchConfiguration("log_level").perform(context),
    ]
    if skip_cameras:
        argv.append("--allow-missing-cameras")
    if LaunchConfiguration("dry_run").perform(context).strip().lower() in ("1", "true", "yes"):
        argv.append("--dry-run")
    task = LaunchConfiguration("task").perform(context).strip()
    if task:
        argv.extend(["--task", task])
    return argv


def _client_process(context, *args, **kwargs):
    argv = _client_argv(context)
    use_exec = LaunchConfiguration("use_execute_process").perform(context).strip().lower() in (
        "1",
        "true",
        "yes",
    )
    if use_exec:
        return [ExecuteProcess(cmd=["policy_mpc_client", *argv], output="screen", shell=False)]
    return [
        Node(
            package="policy_mpc_client",
            executable="policy_mpc_client",
            name="policy_mpc_client",
            output="screen",
            arguments=argv,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "inference_endpoint",
                default_value="tcp://192.168.201.253:5557",
                description="ZMQ DEALER endpoint for RTC policy server",
            ),
            DeclareLaunchArgument("rtc_max_prefix", default_value="10"),
            DeclareLaunchArgument("rtc_action_horizon", default_value="50"),
            DeclareLaunchArgument("action_hz", default_value="30.0"),
            DeclareLaunchArgument(
                "skip_cameras",
                default_value="true",
                description=(
                    "When true, pass --allow-missing-cameras (dry/dev path). "
                    "Production: launch cameras externally, set false, wired topics used."
                ),
            ),
            DeclareLaunchArgument("dry_run", default_value="false"),
            DeclareLaunchArgument("task", default_value=""),
            DeclareLaunchArgument("log_level", default_value="INFO"),
            DeclareLaunchArgument(
                "use_execute_process",
                default_value="false",
                description="Use ExecuteProcess instead of Node (dev without install)",
            ),
            OpaqueFunction(function=_client_process),
        ]
    )