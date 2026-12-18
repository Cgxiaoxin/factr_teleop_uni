import importlib.util
import subprocess
from pathlib import Path

import pytest

_SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "sync_remote_clock.py"
_spec = importlib.util.spec_from_file_location("sync_remote_clock", _SCRIPT)
src = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(src)


@pytest.mark.parametrize("detail,password_set,expected", [
    ("sudo: a password is required", False, "missing"),
    ("sudo: a password is required", True, "wrong"),
    ("Sorry, try again.\nsudo: 1 incorrect password attempt", True, "wrong"),
    ("sudo: no password was provided", True, "wrong"),
    ("date: invalid date", False, None),
])
def test_classify_sudo_failure(detail, password_set, expected):
    assert src.classify_sudo_failure(detail, password_set) == expected


def test_sudo_message_is_short_and_points_to_config():
    missing = src.sudo_message("missing", "orin")
    wrong = src.sudo_message("wrong", "thor")
    assert missing.startswith("orin 未配置 sudo 密码")
    assert "sudo_passwords.orin" in missing and "ORIN_SUDO_PASSWORD" in missing
    assert wrong.startswith("thor sudo 密码错误")


@pytest.mark.parametrize("skew,fragment", [
    (12.0, "主臂将拒收从臂状态"),
    (-0.8, "主臂将拒收从臂状态"),
    (0.3, "仍在主臂容差内"),
    (-0.3, "仍在主臂容差内"),
    (None, "未测得时钟偏差"),
])
def test_consequence(skew, fragment):
    assert fragment in src.consequence(skew, 1.5, 0.5)


def _completed(rc, out="", err=""):
    return subprocess.CompletedProcess([], rc, stdout=out, stderr=err)


def test_aligned_clock_with_check_sudo_reports_missing_password(monkeypatch, capsys):
    monkeypatch.setattr(src, "_measure_skew", lambda host, timeout: (0.01, 100.0, 99.99))
    monkeypatch.setattr(src, "_ssh", lambda host, cmd, timeout: _completed(
        1, err="sudo: a password is required"))
    skew = src.sync_clock("nvidia@h", max_skew_s=0.15, password=None, timeout=1.0,
                          dry_run=False, label="orin", check_sudo=True)
    assert skew == pytest.approx(0.01)
    assert "orin 未配置 sudo 密码" in capsys.readouterr().out


def test_skewed_clock_with_wrong_password_raises_before_touching_clock(monkeypatch):
    calls = []
    monkeypatch.setattr(src, "_measure_skew", lambda host, timeout: (12.0, 100.0, 88.0))

    def fake_ssh(host, cmd, timeout):
        calls.append(cmd)
        return _completed(1, err="Sorry, try again.\nsudo: 1 incorrect password attempt")

    monkeypatch.setattr(src, "_ssh", fake_ssh)
    with pytest.raises(src.SudoError, match="thor sudo 密码错误"):
        src.sync_clock("user@h", max_skew_s=0.15, password="bad", timeout=1.0,
                       dry_run=False, label="thor")
    assert len(calls) == 1 and "date -u -s" not in calls[0]


def test_main_warn_only_prints_consequence(monkeypatch, capsys):
    monkeypatch.delenv("TELEOP_REMOTE_SUDO_PASSWORD", raising=False)
    monkeypatch.setattr(src, "_measure_skew", lambda host, timeout: (12.0, 100.0, 88.0))
    monkeypatch.setattr(src, "_ssh", lambda host, cmd, timeout: _completed(
        1, err="sudo: a password is required"))
    rc = src.main(["--host", "nvidia@h", "--label", "orin", "--warn-only"])
    out = capsys.readouterr().out
    assert rc == 0
    assert "ERROR: orin 未配置 sudo 密码" in out
    assert "后果: 本机比远端快 12.00s" in out
