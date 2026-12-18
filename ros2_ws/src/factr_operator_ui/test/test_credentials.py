from pathlib import Path

import yaml

from factr_operator_ui.credentials import merge_local_config, sudo_password
from factr_operator_ui.playbooks import _base_env

DEFAULT_YAML = Path(__file__).resolve().parents[1] / "config" / "default.yaml"


def _clear_env(monkeypatch):
    for name in ("TELEOP_REMOTE_SUDO_PASSWORD", "THOR_SUDO_PASSWORD",
                 "ORIN_SUDO_PASSWORD", "_FACTR_SUDO_RESOLVED_FOR", "FACTR_UI_CONFIG_DIR"):
        monkeypatch.delenv(name, raising=False)


def test_default_yaml_ships_empty_passwords():
    data = yaml.safe_load(DEFAULT_YAML.read_text())
    assert data["sudo_passwords"] == {"thor": "", "orin": ""}


def test_local_yaml_overrides_passwords(tmp_path, monkeypatch):
    _clear_env(monkeypatch)
    cfg_dir = tmp_path / "ros2_ws" / "src" / "factr_operator_ui" / "config"
    cfg_dir.mkdir(parents=True)
    (cfg_dir / "operator_ui.local.yaml").write_text("sudo_passwords:\n  orin: secret\n")
    base = {"sudo_passwords": {"thor": "", "orin": ""}, "port": 8765}
    merged = merge_local_config(base, str(tmp_path))
    assert merged["sudo_passwords"] == {"thor": "", "orin": "secret"}
    assert merged["port"] == 8765
    assert base["sudo_passwords"]["orin"] == ""


def test_missing_local_yaml_keeps_config(tmp_path, monkeypatch):
    _clear_env(monkeypatch)
    base = {"sudo_passwords": {"thor": ""}}
    assert merge_local_config(base, str(tmp_path)) == base


def test_password_priority(monkeypatch):
    _clear_env(monkeypatch)
    cfg = {"sudo_passwords": {"thor": "from_cfg", "orin": ""}}
    assert sudo_password(cfg, "thor") == "from_cfg"
    assert sudo_password(cfg, "orin") == ""
    monkeypatch.setenv("ORIN_SUDO_PASSWORD", "from_env")
    assert sudo_password(cfg, "orin") == "from_env"
    monkeypatch.setenv("TELEOP_REMOTE_SUDO_PASSWORD", "explicit")
    assert sudo_password(cfg, "thor") == "explicit"


def test_password_resolved_for_other_profile_is_ignored(monkeypatch):
    _clear_env(monkeypatch)
    monkeypatch.setenv("TELEOP_REMOTE_SUDO_PASSWORD", "thor_pw")
    monkeypatch.setenv("_FACTR_SUDO_RESOLVED_FOR", "thor")
    cfg = {"sudo_passwords": {"orin": ""}}
    assert sudo_password(cfg, "orin") == ""
    assert sudo_password(cfg, "thor") == "thor_pw"


def test_base_env_always_sets_password_vars(monkeypatch):
    _clear_env(monkeypatch)
    monkeypatch.setenv("TELEOP_REMOTE_SUDO_PASSWORD", "thor_pw")
    monkeypatch.setenv("_FACTR_SUDO_RESOLVED_FOR", "thor")
    env = _base_env("orin", "/repo", {"sudo_passwords": {"orin": ""}})
    assert env["TELEOP_REMOTE_SUDO_PASSWORD"] == ""
    assert env["_FACTR_SUDO_RESOLVED_FOR"] == ""
    env = _base_env("orin", "/repo", {"sudo_passwords": {"orin": "o"}})
    assert env["TELEOP_REMOTE_SUDO_PASSWORD"] == "o"
    assert env["_FACTR_SUDO_RESOLVED_FOR"] == "orin"
