"""Inspect launch actions/configuration without starting hardware processes."""

from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

import pytest
import yaml
from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


PACKAGE = Path(__file__).resolve().parents[1]
SRC = PACKAGE.parent
SHARES = {
    "teleop_bringup": PACKAGE,
    "factr_leader": SRC / "leaders/factr_leader",
    "factr_leader_description": SRC / "leaders/factr_leader_description",
    "skye_robot_driver": SRC / "followers/skye_robot_driver",
    "skye_robot_description": SRC / "followers/skye_robot_description",
}


def expand(monkeypatch, **overrides):
    import ament_index_python.packages
    monkeypatch.setattr(ament_index_python.packages, "get_package_share_directory", lambda name: str(SHARES[name]))
    module = runpy.run_path(str(PACKAGE / "launch/factr_skye.launch.py"))
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    nodes = []
    for action in module["generate_launch_description"]().entities:
        if isinstance(action, OpaqueFunction):
            nodes.extend(x for x in action.execute(context) if isinstance(x, Node))
        else:
            action.execute(context)
    return context, nodes


@pytest.mark.parametrize("side,count", [("left", 2), ("right", 2), ("dual", 3)])
def test_composition_selects_requested_leaders_without_executing(monkeypatch, side, count):
    context, nodes = expand(monkeypatch, side=side)
    assert len(nodes) == count
    assert nodes[0].node_package == "skye_robot_driver"
    assert all(n.node_package == "factr_leader" for n in nodes[1:])
    assert context.launch_configurations["connect_on_startup"] == "false"
    assert context.launch_configurations["robot_ip"] == "127.0.0.1"
    # Merely expanding these substitutions never runs Node.execute().
    for node in nodes:
        node._perform_substitutions(context)
    remaps = dict(nodes[0].expanded_remapping_rules)
    assert remaps["/left_joint_control"] == "/leader/left/command"
    for node in nodes[1:]:
        mapping = dict(node.expanded_remapping_rules)
        assert mapping["/joint_state"].startswith("/follower/")
        assert mapping["/joint_control"].startswith("/leader/")
        assert mapping["/gripper/ctrl"].endswith("/gripper_command")


def test_missing_trajectory_limit_fails_before_nodes_are_returned(monkeypatch, tmp_path):
    data = yaml.safe_load((SHARES["factr_leader"] / "config/orin/grav_comp_m6_left.yaml").read_text())
    data["controller"]["sync_hold_control"]["ruckig"].pop("max_velocity")
    path = tmp_path / "missing_limit.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="max_velocity"):
        expand(monkeypatch, hardware_profile="orin", left_config=str(path))


def test_orin_pairing_expands_with_current_complete_profile(monkeypatch):
    _, nodes = expand(monkeypatch, hardware_profile="orin")
    assert len(nodes) == 3


def test_noninvertible_sync_calibration_is_rejected(monkeypatch, tmp_path):
    data = yaml.safe_load((PACKAGE / "config/factr_skye/thor.yaml").read_text())
    data["factr_leader_right"]["ros__parameters"]["sync_joint_order"] = [0] * 7
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="permutation"):
        expand(monkeypatch, pairing_config=str(path))


@pytest.mark.parametrize("profile", ["thor", "orin"])
def test_driver_and_pairing_config_have_no_duplicate_parameter_ownership(profile):
    driver = SHARES["skye_robot_driver"]
    base = yaml.safe_load((driver / "config/skye_robot.yaml").read_text())["skye_robot_driver"]["ros__parameters"]
    overlay = yaml.safe_load((driver / f"config/profiles/{profile}.yaml").read_text())["skye_robot_driver"]["ros__parameters"]
    pairing = yaml.safe_load((PACKAGE / f"config/factr_skye/{profile}.yaml").read_text())["skye_robot_driver"]["ros__parameters"]
    assert not set(pairing) & (set(base) | set(overlay))
    assert pairing["teleop_mapping_mode"] == "relative"
    assert len(pairing["left_joint_order"]) == 7
    assert pairing["right_joint_signs"][-2:] == ([-1.0, -1.0] if profile == "orin" else [1.0, 1.0])


def test_split_models_resolve_all_mesh_references():
    for name in ("factr_leader_description", "skye_robot_description"):
        share = SHARES[name]
        for urdf in (share / "urdf").glob("*.urdf"):
            root = ET.parse(urdf).getroot()
            for mesh in root.iter("mesh"):
                uri = mesh.attrib["filename"]
                assert uri.startswith("package://" + name + "/")
                assert (share / uri.split("/", 3)[3]).is_file(), uri
