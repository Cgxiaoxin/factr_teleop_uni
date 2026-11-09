# Copyright (c) 2026 lyy
# SPDX-License-Identifier: Apache-2.0

"""Expand real launch actions and inspect commands without starting processes."""

from pathlib import Path
import runpy

import pytest
import yaml

pytest.importorskip("launch_ros")
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage

from factr_leader import launch_support
from factr_leader.config import load_config


PACKAGE_ROOT = Path(__file__).parents[1]


@pytest.fixture
def expand_launch(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    share = tmp_path / "share"
    for profile_dir in ("config/device_a", "config/device_b"):
        (share / profile_dir).mkdir(parents=True)
        for side in ("left", "right"):
            name = f"grav_comp_m6_{side}.yaml"
            document = yaml.safe_load((PACKAGE_ROOT / profile_dir / name).read_text())
            document["dynamixel"].update({
                "joint_offsets": [0.0] * 8, "current_limit_ma": [50.0] * 8,
            })
            document["controller"]["sync_hold_control"]["ruckig"].update({
                "max_velocity": [0.5] * 8, "max_acceleration": [1.0] * 8,
                "max_jerk": [4.0] * 8,
            })
            (share / profile_dir / name).write_text(yaml.safe_dump(document))
    monkeypatch.setattr(launch_support, "get_package_share_directory",
                        lambda package: str(share))
    monkeypatch.setattr(ExecutableInPackage, "perform",
                        lambda self, context: "/test-bin/factr_leader_driver")
    captured = []

    def capture_process(node, context):
        command = [perform_substitutions(context, part) for part in node.cmd]
        parameter_files = [Path(command[i + 1]) for i, arg in enumerate(command)
                           if arg == "--params-file"]
        parameters = [yaml.safe_load(path.read_text()) for path in parameter_files]
        # launch_ros creates the config_path parameter YAML temporarily.
        parameter_files[-1].unlink()
        captured.append((node, command, parameter_files, parameters))
        return []

    monkeypatch.setattr(ExecuteProcess, "execute", capture_process)
    def expand(kind, *, gravity_test=False, limit_test=False, friction_test=False, **arguments):
        context = LaunchContext()
        context.launch_configurations.update(arguments)
        launch_name = (f"gravity_test_m6_{kind}.launch.py" if gravity_test else
                       f"limit_test_m6_{kind}.launch.py" if limit_test else
                       f"friction_test_m6_{kind}.launch.py" if friction_test else
                       f"start_teleop_m6_{kind}.launch.py")
        path = PACKAGE_ROOT / "launch" / launch_name
        description = runpy.run_path(str(path))["generate_launch_description"]()
        for action in description.entities:
            # Reject unexpected actions such as keyboard processes or environment edits.
            assert isinstance(action, (DeclareLaunchArgument, OpaqueFunction))
            children = action.execute(context)
            for node in children or []:
                assert isinstance(node, Node)
                node.execute(context)
        return captured

    expand.share = share
    expand.captured = captured
    return expand


@pytest.mark.parametrize("device", ["device_a", "device_b"])
@pytest.mark.parametrize("kind,sides", [
    ("left", ("left",)), ("right", ("right",)), ("dual", ("left", "right")),
])
def test_launch_devices_sides_and_remaps(expand_launch, device, kind, sides):
    result = expand_launch(kind, leader_device=device)
    assert len(result) == len(sides)
    assert len({node.node_name for node, *_ in result}) == len(sides)
    for side, (node, command, parameter_files, parameters) in zip(sides, result):
        assert node.node_package == "factr_leader"
        assert node.node_executable == "factr_leader_driver"
        assert node.node_name == f"/factr_leader_{side}"
        assert command[command.index("--side") + 1] == side
        assert node.expanded_remapping_rules == [
            ("/joint_state", f"/follower/{side}/joint_states"),
            ("/joint_control", f"/leader/{side}/command"),
            ("/joint_move", f"/{side}_joint_move"),
            ("/leader_arm/current_state", f"/{side}_leader_arm/current_state"),
            ("/leader_arm/target_joint_state", f"/{side}_leader_arm/target_joint_state"),
            ("/gripper/ctrl", f"/leader/{side}/gripper_command"),
        ]
        assert len(parameter_files) == 1
        config_dir = expand_launch.share / "config" / device
        config = config_dir / f"grav_comp_m6_{side}.yaml"
        assert parameters[0][node.node_name]["ros__parameters"] == {
            "config_path": str(config), "sync_diagnostics": False,
            "temperature_publish_rate_hz": 1.0,
        }
        loaded = load_config(config, require_runtime=True)
        assert loaded.dynamixel.current_limit_ma == (50.0,) * 8
        assert loaded.controller.force_feedback_control is None


@pytest.mark.parametrize("absolute", [False, True])
def test_config_override(expand_launch, absolute):
    config = Path("config/device_b/grav_comp_m6_left.yaml")
    if absolute:
        config = expand_launch.share / config
    result = expand_launch("left", left_config=str(config))
    node, _, _, parameters = result[0]
    assert parameters[-1][node.node_name]["ros__parameters"]["config_path"] == str(
        expand_launch.share / "config/device_b/grav_comp_m6_left.yaml")


@pytest.mark.parametrize("kind", ["left", "right", "dual"])
@pytest.mark.parametrize("rate", ["0.0", "2.0"])
def test_launch_forwards_temperature_rate_to_every_arm(expand_launch, kind, rate):
    for node, _, _, parameters in expand_launch(kind, temperature_publish_rate_hz=rate):
        assert parameters[0][node.node_name]["ros__parameters"]["temperature_publish_rate_hz"] == float(rate)


def test_default_device_is_device_a(expand_launch):
    node, _, _, parameters = expand_launch("left")[0]
    assert parameters[-1][node.node_name]["ros__parameters"]["config_path"] == str(
        expand_launch.share / "config/device_a/grav_comp_m6_left.yaml")


def test_relative_config_path_uses_package_share(expand_launch):
    result = expand_launch("left", left_config="config/device_a/grav_comp_m6_left.yaml")
    node, _, _, parameters = result[0]
    assert parameters[0][node.node_name]["ros__parameters"]["config_path"] == str(
        expand_launch.share / "config/device_a/grav_comp_m6_left.yaml")


@pytest.mark.parametrize("arguments,match", [
    ({"leader_device": "invalid"}, "is not valid"),
    ({"left_config": "missing.yaml"}, "left_config file does not exist"),
])
def test_invalid_arguments_never_start_processes(expand_launch, arguments, match):
    with pytest.raises(RuntimeError, match=match):
        expand_launch("left", **arguments)
    assert not expand_launch.captured


def test_dual_checks_both_files_before_starting_either_arm(expand_launch):
    with pytest.raises(RuntimeError, match="right_config file does not exist"):
        expand_launch("dual", right_config="missing.yaml")
    assert not expand_launch.captured


def test_dual_rejects_missing_right_current_limit_before_starting_left(expand_launch):
    document = yaml.safe_load((PACKAGE_ROOT / "config/device_a/grav_comp_m6_right.yaml").read_text())
    document["dynamixel"].pop("current_limit_ma")
    bad = expand_launch.share / "right_without_current_limit.yaml"
    bad.write_text(yaml.safe_dump(document))
    with pytest.raises(RuntimeError, match="right_config invalid: .*dynamixel.current_limit_ma is required"):
        expand_launch("dual", right_config=str(bad))
    assert not expand_launch.captured


def test_dual_rejects_missing_right_ruckig_limit_before_starting_left(expand_launch):
    document = yaml.safe_load((PACKAGE_ROOT / "config/device_a/grav_comp_m6_right.yaml").read_text())
    document["dynamixel"].update({"joint_offsets": [0.0] * 8, "current_limit_ma": [50.0] * 8})
    document["controller"]["sync_hold_control"]["ruckig"].pop("max_velocity")
    bad = expand_launch.share / "right_without_limits.yaml"
    bad.write_text(yaml.safe_dump(document))
    with pytest.raises(RuntimeError, match="right_config invalid: .*ruckig.max_velocity is required"):
        expand_launch("dual", right_config=str(bad))
    assert not expand_launch.captured


def test_profile_configuration_matches_leader_devices_and_preserves_gains():
    device_a_left, device_a_right = [load_config(PACKAGE_ROOT / "config/device_a" / f"grav_comp_m6_{side}.yaml")
                             for side in ("left", "right")]
    left, right = [load_config(PACKAGE_ROOT / "config/device_b" / f"grav_comp_m6_{side}.yaml")
                   for side in ("left", "right")]
    assert device_a_left.dynamixel.dynamixel_port == "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBEO9L1-if00-port0"
    assert device_a_right.dynamixel.dynamixel_port == "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBEO8WL-if00-port0"
    assert device_a_right.dynamixel.joint_signs == (1, -1, 1, -1, 1, 1, 1, 1)
    # Each physical leader arm keeps its own persistent USB serial identifier.
    assert left.dynamixel.dynamixel_port == "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTB8HNOT-if00-port0"
    assert right.dynamixel.dynamixel_port == "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAO51EA-if00-port0"
    assert left.dynamixel.dynamixel_port != right.dynamixel.dynamixel_port
    assert left.dynamixel.dynamixel_port != device_a_left.dynamixel.dynamixel_port
    assert right.dynamixel.joint_signs == (1, -1, 1, -1, 1, -1, -1, -1)
    assert left.controller.joint_gravity_comp.gain == (0.5, 0.2, 0.7, 0.6, 1.0, 0.8, 1.0)
    assert right.controller.joint_gravity_comp.gain == (0.5, 0.2, 0.7, 0.6, 1.0, 0.8, 1.0)
    assert device_a_left.controller.limit_barrier_control.enable
    assert device_a_right.controller.limit_barrier_control.enable
    assert left.controller.limit_barrier_control.enable
    assert right.controller.limit_barrier_control.enable
    assert device_a_left.controller.limit_barrier_control.joint.limit_min[-1] == -0.8
    assert left.controller.limit_barrier_control.joint.limit_min[-1] == -1.5
    assert device_a_right.controller.limit_barrier_control.joint.limit_min[-1] == -0.8
    assert right.controller.limit_barrier_control.joint.limit_min[-1] == -1.5


@pytest.mark.parametrize("side", ["left", "right"])
def test_gravity_launch_accepts_calibration_without_ruckig_limits(expand_launch, side):
    config = PACKAGE_ROOT / "config/device_a" / f"grav_comp_m6_{side}.yaml"
    node, command, _, parameters = expand_launch(
        side, gravity_test=True, config_path=str(config), joint_id="6",
        gain_scale="0.5", current_limit_ma="20", ramp_seconds="2",
        max_duration_seconds="5",
    )[0]
    assert command[command.index("--side") + 1] == side
    values = parameters[0][node.node_name]["ros__parameters"]
    assert values["gravity_test_only"] is True
    assert values["gravity_test_joint_id"] == 6
    assert values["gravity_test_current_limit_ma"] == 20.0


def test_gravity_launch_rejects_cap_above_test_limit(expand_launch):
    with pytest.raises(RuntimeError, match="current cap must not exceed 50 mA"):
        expand_launch(
            "left", gravity_test=True,
            config_path=str(PACKAGE_ROOT / "config/device_a/grav_comp_m6_left.yaml"),
            joint_id="1", gain_scale="0.5", current_limit_ma="51",
            ramp_seconds="2", max_duration_seconds="5",
        )
    assert not expand_launch.captured


@pytest.mark.parametrize("side", ["left", "right"])
def test_limit_launch_accepts_calibration_without_ruckig_limits(expand_launch, side):
    config = PACKAGE_ROOT / "config/device_a" / f"grav_comp_m6_{side}.yaml"
    node, command, _, parameters = expand_launch(
        side, limit_test=True, config_path=str(config), joint_id="8",
        gain_scale="0.5", current_limit_ma="20", ramp_seconds="2",
        max_duration_seconds="5",
    )[0]
    assert command[command.index("--side") + 1] == side
    values = parameters[0][node.node_name]["ros__parameters"]
    assert values["limit_test_only"] is True
    assert values["limit_test_joint_id"] == 8
    assert values["limit_test_current_limit_ma"] == 20.0


def test_limit_launch_rejects_invalid_id_before_process(expand_launch):
    with pytest.raises(RuntimeError, match="joint_id must be 1..8"):
        expand_launch(
            "left", limit_test=True,
            config_path=str(PACKAGE_ROOT / "config/device_a/grav_comp_m6_left.yaml"),
            joint_id="9", gain_scale="0.5", current_limit_ma="20",
            ramp_seconds="2", max_duration_seconds="5",
        )
    assert not expand_launch.captured


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("enabled", ["true", "false"])
@pytest.mark.parametrize("duration", ["5", "300"])
def test_friction_launch_accepts_test_and_control_run(expand_launch, side, enabled, duration):
    config = PACKAGE_ROOT / "config/device_a" / f"grav_comp_m6_{side}.yaml"
    node, command, _, parameters = expand_launch(
        side, friction_test=True, config_path=str(config), joint_id="6",
        gain_scale="0.5", current_limit_ma="20", ramp_seconds="2",
        max_duration_seconds=duration, enabled=enabled,
    )[0]
    assert command[command.index("--side") + 1] == side
    values = parameters[0][node.node_name]["ros__parameters"]
    assert values["friction_test_only"] is True
    assert values["friction_test_joint_id"] == 6
    assert values["friction_test_enabled"] is (enabled == "true")
    assert values["friction_test_max_duration_seconds"] == float(duration)


def test_friction_launch_rejects_gripper_id(expand_launch):
    with pytest.raises(RuntimeError, match="joint_id must be 1..7"):
        expand_launch(
            "left", friction_test=True,
            config_path=str(PACKAGE_ROOT / "config/device_a/grav_comp_m6_left.yaml"),
            joint_id="8", gain_scale="0.5", current_limit_ma="20",
            ramp_seconds="2", max_duration_seconds="5", enabled="true",
        )
    assert not expand_launch.captured


def test_sync_diagnostics_launch_parameter_is_typed_bool(expand_launch):
    node, _, _, parameters = expand_launch("left", sync_diagnostics="true")[0]
    assert parameters[0][node.node_name]["ros__parameters"]["sync_diagnostics"] is True
