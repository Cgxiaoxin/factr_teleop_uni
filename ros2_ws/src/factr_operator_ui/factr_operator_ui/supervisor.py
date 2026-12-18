"""Session orchestration: precheck, playbook steps, watchdog."""

from __future__ import annotations

import logging
import os
import subprocess
import time
from collections.abc import Callable

from factr_operator_ui.feedback_monitor import FeedbackMonitor
from factr_operator_ui.playbooks import fastdds_profile_path, playbook_for
from factr_operator_ui.process_step import ProcessStep
from factr_operator_ui.session_log import SessionRecorder
from factr_operator_ui.session_state import SessionLogic, SessionState, UiMode
from factr_operator_ui.teardown import (
    marvin_container_name,
    run_safe_teardown,
    teardown_effective_bool,
)

logger = logging.getLogger(__name__)

# Used when cleanup_stale_commands is empty but a residual launch must be cleared.
_DEFAULT_DRIVER_CLEANUP: list[list[str]] = [
    ["pkill", "-f", "factr_wbc.launch"],
    ["pkill", "-f", "factr_leader_driver"],
    ["pkill", "-f", "wbc_robot_bridge"],
]

# Fallback when config/default.yaml has no controller_ips map.
_DEFAULT_CONTROLLER_IPS: dict[str, str] = {
    "thor": "user@6.6.7.101",
    "orin": "nvidia@6.6.7.100",
}


class SessionSupervisor:
    """Drive SessionLogic through precheck, playbook steps, and teardown."""

    def __init__(
        self,
        repo_root: str,
        cfg: dict,
        health_fn: Callable[[str], bool],
        *,
        precheck_fn: Callable[[], tuple[bool, str]] | None = None,
        on_before_stop: Callable[[], None] | None = None,
        on_degraded: Callable[[], None] | None = None,
        recorder: SessionRecorder | None = None,
        feedback_monitor: FeedbackMonitor | None = None,
    ) -> None:
        self.repo_root = repo_root
        self.cfg = cfg
        self.health_fn = health_fn
        self.precheck_fn = precheck_fn or self._default_precheck
        self.on_before_stop = on_before_stop
        self.on_degraded = on_degraded
        self.recorder = recorder
        self.feedback_monitor = feedback_monitor
        self.logic = SessionLogic()
        self._step_defs: list[dict] = []
        self._steps: list[ProcessStep] = []
        self._current_index = 0
        self._step_deadline: float | None = None
        self._last_fail_msg = ""
        self._last_state = self.logic.state()

    def record_event(self, kind: str, **fields) -> None:
        if self.recorder is not None:
            self.recorder.event(kind, **fields)

    def start(self, profile: str, mode: UiMode) -> tuple[bool, str]:
        if not self.logic.begin_start(profile, mode):
            return False, "无法启动：当前状态不允许开始会话"
        if self.recorder is not None:
            self.recorder.begin(profile, mode.name)
        self._note_state()

        ok, msg = self.precheck_fn()
        if not ok:
            self.logic.precheck_fail()
            self._last_fail_msg = msg
            self._note_state()
            if self.recorder is not None:
                self.recorder.end("PRECHECK_FAILED", msg)
            return False, msg

        if not self.logic.precheck_ok():
            return False, "预检状态异常"
        self._note_state()
        if self.recorder is not None:
            self.recorder.mark_remote(self._controller_ip_for_profile(profile))

        log_ring_size = int(self.cfg.get("log_ring_size", 2000))
        self._step_defs = playbook_for(mode, self.repo_root, profile, self.cfg)
        self._steps = [
            ProcessStep(
                step_id=spec["id"],
                argv=list(spec["argv"]),
                env=dict(spec.get("env") or {}),
                health_check=lambda key=spec["health_key"]: self.health_fn(key),
                timeout_s=float(
                    spec.get("timeout_s", self.cfg.get("step_timeout_s", 120.0))
                ),
                log_ring_size=log_ring_size,
                log_sink=(
                    self.recorder.step_sink(spec["id"]) if self.recorder is not None else None
                ),
            )
            for spec in self._step_defs
        ]
        self._current_index = 0
        self._step_deadline = None
        return True, ""

    def _note_state(self) -> None:
        """Log state transitions; arm the feedback monitor only once READY."""
        state = self.logic.state()
        if state == self._last_state:
            return
        prev, self._last_state = self._last_state, state
        fields = {"from": prev.name, "to": state.name}
        if state == SessionState.STARTING and self._current_index < len(self._step_defs):
            fields["step"] = self._step_defs[self._current_index]["id"]
        if state in (SessionState.FAILED, SessionState.PRECHECK) and self._last_fail_msg:
            fields["message"] = self._last_fail_msg
        self.record_event("state", **fields)
        if self.feedback_monitor is not None:
            self.feedback_monitor.set_active(
                state in (SessionState.READY, SessionState.RUNNING, SessionState.DEGRADED)
            )

    def retry_step(self) -> tuple[bool, str]:
        if self.logic.state() != SessionState.FAILED:
            return False, "当前状态不可重试"
        if not self._steps or self._current_index >= len(self._steps):
            return False, "无可重试步骤"
        if not self.logic.resume_starting():
            return False, "无法恢复启动状态"

        self._step_deadline = None
        self.record_event("retry_step", step=self._step_defs[self._current_index]["id"])
        return True, ""

    def stop(self, reason: str = "operator") -> tuple[bool, str]:
        end_state = self.logic.state()
        if not self.logic.begin_stop():
            if self.logic.state() == SessionState.IDLE:
                return False, "当前无活跃会话"
            return False, "无法结束会话"
        self.record_event("stop", reason=reason, state=end_state.name)
        self._note_state()

        if self.on_before_stop is not None:
            try:
                self.on_before_stop()
            except Exception:  # noqa: BLE001 - teardown continues regardless
                logger.exception("on_before_stop failed")

        for step in reversed(self._steps):
            step.terminate()

        try:
            notes = run_safe_teardown(
                self.repo_root, self.cfg, mode=self.logic.mode()
            )
            for note in notes:
                logger.warning("safe teardown: %s", note)
        except Exception:  # noqa: BLE001 - must still reach IDLE
            logger.exception("run_safe_teardown failed")

        self._step_defs = []
        self._steps = []
        self._current_index = 0
        self._step_deadline = None

        idle = self.logic.mark_idle()
        self._note_state()
        if self.recorder is not None:
            extra = (
                {"feedback": self.feedback_monitor.stats()}
                if self.feedback_monitor is not None else None
            )
            self.recorder.end(end_state.name, reason, extra)
        if not idle:
            return False, "结束会话状态异常"
        return True, ""

    def tick(self) -> None:
        state = self.logic.state()
        if state == SessionState.STARTING:
            self._tick_starting()
        elif state in (SessionState.READY, SessionState.RUNNING):
            if not self.health_fn("driver") and self.logic.mark_degraded():
                self._note_state()
                if self.recorder is not None:
                    self.recorder.anomaly("follower /joint_states lost (DEGRADED)")
                if self.on_degraded is not None:
                    try:
                        self.on_degraded()
                    except Exception:  # noqa: BLE001 - degrade path must not raise
                        logger.exception("on_degraded failed")
        if self.feedback_monitor is not None:
            self.feedback_monitor.poll()
        self._note_state()

    def snapshot_fields(self) -> dict:
        state = self.logic.state()
        step_id = None
        if state == SessionState.STARTING and self._current_index < len(self._step_defs):
            step_id = self._step_defs[self._current_index]["id"]
        mode = self.logic.mode()
        return {
            "state": state.name,
            "profile": self.logic.profile(),
            "mode": mode.name if mode else None,
            "step": step_id,
        }

    def step_logs(self, step_id: str, n: int = 200) -> list[str]:
        for step in self._steps:
            if step.step_id == step_id:
                return step.logs.tail(n)
        return []

    def step_pinned(self, step_id: str) -> list[str]:
        for step in self._steps:
            if step.step_id == step_id:
                return step.pinned.tail(20)
        return []

    def run_cleanup_stale(self) -> tuple[bool, str]:
        commands = self.cfg.get("cleanup_stale_commands") or []
        if not commands:
            return True, (
                "未配置清理命令：config/default.yaml 的 cleanup_stale_commands 为空，"
                "请按注释示例填写后重试"
            )
        return self._run_cleanup_commands(commands)

    def restart_remote_bringup(self, profile: str | None = None) -> tuple[bool, str]:
        """Kill remote pnc then ensure bringup + /control/recover (efficient SSH)."""
        key = (profile or self.logic.profile() or "thor").strip().lower()
        script = os.path.join(
            self.repo_root, "docs", "script", "restart_remote_bringup.sh"
        )
        if not os.path.isfile(script):
            return False, f"找不到重启脚本: {script}"
        env = os.environ.copy()
        env["ROBOT_PROFILE"] = key
        # Prefer controller SSH from UI config when set.
        ips = self.cfg.get("controller_ips") or {}
        if isinstance(ips, dict) and ips.get(key):
            env["REMOTE_SSH"] = str(ips[key])
            env["FACTR_PROFILE_LOCK"] = "1"
        body_ips = self.cfg.get("body_ips") or {}
        if isinstance(body_ips, dict) and body_ips.get(key):
            env["ROBOT_BODY_IP"] = str(body_ips[key])
            env["FACTR_PROFILE_LOCK"] = "1"
        timeout_s = float(self.cfg.get("bringup_restart_timeout_s", 120.0))
        try:
            result = subprocess.run(
                ["bash", script],
                capture_output=True,
                text=True,
                timeout=timeout_s,
                env=env,
            )
        except subprocess.TimeoutExpired:
            return False, f"重启运控基座超时（>{timeout_s:.0f}s）"
        except OSError as exc:
            return False, f"重启运控基座失败: {exc}"
        out = (result.stdout or "").strip()
        err = (result.stderr or "").strip()
        if out:
            for line in out.splitlines()[-40:]:
                logger.info("bringup restart: %s", line)
        if err:
            for line in err.splitlines()[-40:]:
                logger.warning("bringup restart stderr: %s", line)
        if result.returncode != 0:
            detail = err or out or f"exit {result.returncode}"
            return False, f"重启运控基座失败: {detail[-500:]}"
        return True, "运控基座已重启并 recover"

    @staticmethod
    def _cleanup_argv_ok(argv: list, returncode: int) -> bool:
        # pkill/killall: 1 means no matching process (already clean).
        if argv and argv[0] in ("pkill", "killall") and returncode in (0, 1):
            return True
        # docker rm -f: 1 often means container already absent.
        if (
            len(argv) >= 2
            and argv[0] == "docker"
            and argv[1] == "rm"
            and returncode in (0, 1)
        ):
            return True
        return returncode == 0

    def _run_cleanup_commands(self, commands: list) -> tuple[bool, str]:
        for argv in commands:
            if not isinstance(argv, list) or not argv:
                return False, "清理命令格式无效"
            try:
                result = subprocess.run(
                    argv,
                    capture_output=True,
                    text=True,
                    timeout=120.0,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                return False, f"清理失败: {exc}"
            if not self._cleanup_argv_ok(argv, result.returncode):
                cmd = " ".join(str(part) for part in argv)
                return False, f"清理命令失败 ({cmd})"
        return True, "清理完成"

    def _count_skye_robot_driver(self) -> int:
        try:
            result = subprocess.run(
                ["pgrep", "-fc", "skye_robot_driver"],
                capture_output=True,
                text=True,
                timeout=5.0,
            )
            if result.returncode == 0:
                return int(result.stdout.strip())
        except (ValueError, OSError, subprocess.TimeoutExpired):
            return 0
        return 0

    def _tick_starting(self) -> None:
        if not self._steps:
            self.logic.mark_ready()
            return

        if self._current_index >= len(self._steps):
            self.logic.mark_ready()
            return

        step = self._steps[self._current_index]
        spec = self._step_defs[self._current_index]

        if self._step_deadline is None:
            step.start()
            self._step_deadline = time.monotonic() + step.timeout_s
            return

        if self.health_fn(spec["health_key"]):
            self._current_index += 1
            self._step_deadline = None
            if self._current_index >= len(self._steps):
                self.logic.mark_ready()
            return

        if time.monotonic() >= self._step_deadline:
            if spec.get("optional"):
                self._current_index += 1
                self._step_deadline = None
                if self._current_index >= len(self._steps):
                    self.logic.mark_ready()
            else:
                self._last_fail_msg = f"步骤 {spec['id']} 健康检查超时"
                self.logic.mark_failed()
                self._note_state()
                if self.recorder is not None:
                    self.recorder.anomaly(self._last_fail_msg)

    def _controller_ip_for_profile(self, profile: str | None) -> str:
        ips = self.cfg.get("controller_ips") or {}
        if not isinstance(ips, dict):
            ips = {}
        key = (profile or "thor").strip().lower()
        if key in ips and ips[key]:
            return str(ips[key])
        return _DEFAULT_CONTROLLER_IPS.get(key, _DEFAULT_CONTROLLER_IPS["thor"])

    @staticmethod
    def _is_docker_rm_argv(argv: list) -> bool:
        return len(argv) >= 2 and argv[0] == "docker" and argv[1] == "rm"

    def _cleanup_commands_for_precheck(
        self,
        *,
        skip_docker_rm: bool,
        keep_launch: bool,
    ) -> list[list[str]]:
        raw_commands = self.cfg.get("cleanup_stale_commands")
        if raw_commands is None:
            commands = list(_DEFAULT_DRIVER_CLEANUP)
        else:
            commands = list(raw_commands)
        if skip_docker_rm:
            commands = [argv for argv in commands if not self._is_docker_rm_argv(argv)]
        elif teardown_effective_bool(self.cfg, "docker_rm", self.logic.mode()):
            if not any(self._is_docker_rm_argv(argv) for argv in commands):
                commands = list(commands) + [
                    ["docker", "rm", "-f", marvin_container_name(self.cfg)]
                ]
        if keep_launch:
            skip_tokens = (
                "skye_robot_driver",
                "factr_teleop",
                "skye_factr_teleop",
                "skye_marvin_m6",
                "teleop.sh",
            )
            commands = [
                argv
                for argv in commands
                if not any(tok in " ".join(str(p) for p in argv) for tok in skip_tokens)
            ]
        return commands

    def _run_precheck_cleanup(self, commands: list[list[str]]) -> tuple[bool, str]:
        if not commands:
            return True, "ok"
        ok, reason = self._run_cleanup_commands(commands)
        if not ok:
            return False, f"启动前清理失败: {reason}"
        time.sleep(0.3)
        logger.info("启动前已执行残留进程清理")
        return True, "ok"

    def _teleop_record_precheck(self, profile: str | None) -> tuple[bool, str]:
        commands = self._cleanup_commands_for_precheck(
            skip_docker_rm=True,
            keep_launch=False,
        )
        ok, reason = self._run_precheck_cleanup(commands)
        if not ok:
            return False, reason

        controller = self._controller_ip_for_profile(profile)
        # controller may be user@host or bare IP.
        if "@" in controller:
            thor_ssh = controller
            ping_host = controller.split("@", 1)[1]
        else:
            key = (profile or "thor").strip().lower()
            user = "nvidia" if key == "orin" else "user"
            thor_ssh = os.environ.get("THOR_SSH") or os.environ.get("REMOTE_SSH") or f"{user}@{controller}"
            ping_host = controller
        try:
            ping = subprocess.run(
                ["ping", "-c", "1", "-W", "1", ping_host],
                capture_output=True,
                text=True,
                timeout=5.0,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, f"网络预检失败: {exc}"
        if ping.returncode != 0:
            return False, f"无法 ping 通 {ping_host}"

        try:
            ssh = subprocess.run(
                [
                    "ssh",
                    "-o",
                    "BatchMode=yes",
                    "-o",
                    "ConnectTimeout=5",
                    thor_ssh,
                    "true",
                ],
                capture_output=True,
                text=True,
                timeout=15.0,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, f"SSH 预检失败 ({thor_ssh}): {exc}"
        if ssh.returncode != 0:
            detail = (ssh.stderr or ssh.stdout or "").strip()
            return False, detail or f"SSH 不可用: {thor_ssh}（需密钥 BatchMode）"

        script = os.path.join(self.repo_root, "docs", "script", "start_teleop_local.sh")
        if not os.path.isfile(script):
            return False, f"缺少本地启动脚本: {script}"
        return True, "ok"

    def _dagger_precheck(self, profile: str | None) -> tuple[bool, str]:
        precheck_cfg = self.cfg.get("precheck", {})
        controller_ip = self._controller_ip_for_profile(profile)

        if not precheck_cfg.get("skip_ping", False):
            try:
                result = subprocess.run(
                    ["ping", "-c", "1", "-W", "1", controller_ip],
                    capture_output=True,
                    text=True,
                    timeout=5.0,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                return False, f"网络预检失败: {exc}"
            if result.returncode != 0:
                label = (profile or "thor").upper()
                return False, f"无法 ping 通 {label} ({controller_ip})"

        xml_path = fastdds_profile_path(self.repo_root)
        if not os.path.isfile(xml_path):
            return False, f"缺少 FastDDS 配置: {xml_path}"

        mode = self.logic.mode()
        allow = bool(self.cfg.get("allow_existing_driver", False))
        first_reuse_launch = False
        if profile is not None and mode is not None:
            steps = playbook_for(mode, self.repo_root, profile, self.cfg)
            first_id = steps[0].get("id") if steps else None
            first_reuse_launch = first_id in ("driver", "teleop")

        count = self._count_skye_robot_driver()
        keep_launch = allow and first_reuse_launch and count > 0

        commands = self._cleanup_commands_for_precheck(
            skip_docker_rm=False,
            keep_launch=keep_launch,
        )

        if commands:
            ok, reason = self._run_precheck_cleanup(commands)
            if not ok:
                return False, reason

        if self._count_skye_robot_driver() > 0 and not keep_launch:
            return False, "检测到残留 skye_robot_driver，自动清理后仍存在"
        if count > 0 and not keep_launch:
            logger.warning("已自动清理残留进程（含 driver）")

        return True, "ok"

    def _default_precheck(self) -> tuple[bool, str]:
        profile = self.logic.profile()
        mode = self.logic.mode()
        if mode in (UiMode.teleop_record, UiMode.dagger):
            return self._teleop_record_precheck(profile)
        return False, "不支持的会话模式"
