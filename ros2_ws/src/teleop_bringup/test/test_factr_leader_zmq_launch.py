"""Inspect factr_leader_zmq launch without hardware."""

from pathlib import Path
import runpy

import pytest
from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


PACKAGE = Path(__file__).resolve().parents[1]
SRC = PACKAGE.parent
SHARES = {
    "teleop_bringup": PACKAGE,
    "factr_leader": SRC / "leaders/factr_leader",
    "factr_leader_description": SRC / "leaders/factr_leader_description",
    "wbc_robot_bridge": SRC / "followers/wbc_robot_bridge",
    "teleop_mapping": SRC / "teleop_mapping",
    "teleop_zmq_gateway": SRC / "teleop_hitl/teleop_zmq_gateway",
}


def expand(monkeypatch, **overrides):
    import ament_index_python.packages

    monkeypatch.setattr(
        ament_index_python.packages,
        "get_package_share_directory",
        lambda name: str(SHARES[name]),
    )
    monkeypatch.setattr(
        ament_index_python.packages,
        "get_package_prefix",
        lambda name: str(SHARES.get(name, PACKAGE)),
    )
    module = runpy.run_path(str(PACKAGE / "launch/factr_leader_zmq.launch.py"))
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "leader_device": "device_a",
            "side": "dual",
            "thor_zmq": "tcp://127.0.0.1:5600",
            "pairing_config": "",
            "left_config": "",
            "right_config": "",
            "sync_diagnostics": "false",
            "temperature_publish_rate_hz": "1.0",
            "sync_remote_clock": "false",
            "remote_clock_host": "user@6.6.7.101",
            "remote_clock_max_skew": "0.15",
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


def _remap_map(context, node):
    node._perform_substitutions(context)
    return dict(node._Node__expanded_remappings)


def test_leader_zmq_remaps_and_no_bridge(monkeypatch):
    context, nodes = expand(monkeypatch, side="dual")
    packages = [n.node_package for n in nodes]
    assert "wbc_robot_bridge" not in packages
    assert "hitl_dagger" not in packages
    assert packages.count("factr_leader") == 2
    assert "teleop_zmq_gateway" in packages
    left = _remap_map(context, nodes[0])
    assert left["/joint_control"] == "/skye/teleop_action_left"
    assert left["/gripper/ctrl"] == "/skye/teleop_gripper_left"
    assert left["/joint_state"] == "/follower/left/joint_states"


def test_leader_zmq_left_only_node_count(monkeypatch):
    _, nodes = expand(monkeypatch, side="left")
    assert len(nodes) == 2  # leader + zmq client
    assert nodes[0].node_package == "factr_leader"
    assert nodes[1].node_package == "teleop_zmq_gateway"
