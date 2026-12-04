"""Inspect factr_wbc launch without starting hardware processes."""

from pathlib import Path
import runpy

import pytest
import yaml
from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


PACKAGE = Path(__file__).resolve().parents[1]
SRC = PACKAGE.parent
SHARES = {
    "teleop_bringup": PACKAGE,
    "factr_leader": SRC / "leaders/factr_leader",
    "factr_leader_description": SRC / "leaders/factr_leader_description",
    "wbc_robot_bridge": SRC / "followers/wbc_robot_bridge",
    "teleop_mapping": SRC / "teleop_mapping",
}


def expand(monkeypatch, **overrides):
    import ament_index_python.packages

    monkeypatch.setattr(
        ament_index_python.packages,
        "get_package_share_directory",
        lambda name: str(SHARES[name]),
    )
    module = runpy.run_path(str(PACKAGE / "launch/factr_wbc.launch.py"))
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "leader_device": "device_a",
            "side": "dual",
            "connect_on_startup": "false",
            "servoing_mode": "impedance",
            "rt_group": "AB",
            "enable_gripper": "true",
            "hitl_enable": "false",
            "pairing_config": "",
            "left_config": "",
            "right_config": "",
            "sync_diagnostics": "false",
            "temperature_publish_rate_hz": "1.0",
            "sync_remote_clock": "false",
            "remote_clock_host": "user@6.6.7.101",
            "remote_clock_max_skew": "0.05",
        }
    )
    context.launch_configurations.update(overrides)
    nodes = []
    for action in module["generate_launch_description"]().entities:
        if isinstance(action, OpaqueFunction):
            nodes.extend(x for x in action.execute(context) if isinstance(x, Node))
        else:
            action.execute(context)
    return context, nodes


@pytest.mark.parametrize("side,count", [("left", 2), ("right", 2), ("dual", 3)])
def test_wbc_composition_node_count(monkeypatch, side, count):
    _, nodes = expand(monkeypatch, side=side)
    assert len(nodes) == count
    assert nodes[0].node_package == "wbc_robot_bridge"
    assert all(n.node_package == "factr_leader" for n in nodes[1:])


def test_default_pairing_device_a(monkeypatch):
    context, nodes = expand(monkeypatch, leader_device="device_a")
    pairing = PACKAGE / "config/factr_wbc/device_a_wbc_thor.yaml"
    assert pairing.is_file()
    for node in nodes:
        node._perform_substitutions(context)
    params = evaluate_parameters(context, nodes[0]._Node__parameters)
    assert params[0] == SHARES["wbc_robot_bridge"] / "config/wbc_robot_bridge.yaml"
    assert params[1] == pairing
    assert params[2]["connect_on_startup"] is False


def test_missing_pairing_rejected(monkeypatch, tmp_path):
    with pytest.raises(ValueError, match="pairing_config"):
        expand(monkeypatch, pairing_config=str(tmp_path / "missing.yaml"))


def test_pairing_requires_wbc_block(monkeypatch, tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump({"factr_leader_left": {"ros__parameters": {}}}))
    with pytest.raises(ValueError, match="wbc_robot_bridge"):
        expand(monkeypatch, pairing_config=str(path))


def _leader_remap_map(context, node):
    node._perform_substitutions(context)
    return dict(node._Node__expanded_remappings)


def test_default_leader_remaps_direct_to_bridge(monkeypatch):
    context, nodes = expand(monkeypatch, side="left")
    remaps = _leader_remap_map(context, nodes[1])
    assert remaps["/joint_control"] == "/leader/left/command"
    assert remaps["/gripper/ctrl"] == "/leader/left/gripper_command"


def test_hitl_enable_remaps_leader_to_skye_teleop(monkeypatch):
    context, nodes = expand(monkeypatch, side="dual", hitl_enable="true")
    left = _leader_remap_map(context, nodes[1])
    right = _leader_remap_map(context, nodes[2])
    assert left["/joint_control"] == "/skye/teleop_action_left"
    assert left["/gripper/ctrl"] == "/skye/teleop_gripper_left"
    assert right["/joint_control"] == "/skye/teleop_action_right"
    assert right["/gripper/ctrl"] == "/skye/teleop_gripper_right"
