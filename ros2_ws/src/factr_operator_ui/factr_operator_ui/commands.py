"""Command whitelist and session-aware permission checks."""

from __future__ import annotations

from factr_operator_ui.session_state import SessionLogic, SessionState, UiMode

ALLOWED_OPS: frozenset[str] = frozenset(
    {
        "switch_sync",
        "switch_teleop",
        "switch_stop",
        "align_start",
        "align_cancel",
        "recorder_start",
        "recorder_stop",
        "start_policy",
        "takeover",
        "enter_teleop",
        "return",
        "emergency_stop",
        "hold_current",
        "stop_motion",
        "drag_start",
        "drag_stop",
        "go_home_left_load",
        "go_home_left_unload",
        "go_home_right_load",
        "go_home_right_unload",
        "leader_left_off",
        "leader_left_on",
        "leader_right_off",
        "leader_right_on",
    }
)

_HOME_OPS = (
    "go_home_left_load",
    "go_home_left_unload",
    "go_home_right_load",
    "go_home_right_unload",
)
_ARM_OPS = frozenset({"drag_start", "drag_stop", *_HOME_OPS})
_TELEOP_ACTIVE = ("TELEOP_SYNCING", "SYNCED", "TELEOP")
_ARM_BUSY_PHASES = ("switching", "homing")

_LEADER_GATE_OPS = frozenset(
    {
        "leader_left_off",
        "leader_left_on",
        "leader_right_off",
        "leader_right_on",
    }
)

_TELEOP_OPS = frozenset(
    {
        "switch_sync",
        "switch_teleop",
        "switch_stop",
        "align_start",
        "align_cancel",
        "drag_start",
        "drag_stop",
        "go_home_left_load",
        "go_home_left_unload",
        "go_home_right_load",
        "go_home_right_unload",
        "leader_left_off",
        "leader_left_on",
        "leader_right_off",
        "leader_right_on",
    }
)

_DAGGER_OPS = frozenset({"start_policy", "takeover", "enter_teleop", "return"})

_COMMON_OPS = frozenset(
    {
        "recorder_start",
        "recorder_stop",
        "hold_current",
        "stop_motion",
    }
)

_OPERATIONAL_STATES = frozenset(
    {SessionState.READY, SessionState.RUNNING, SessionState.DEGRADED}
)


def validate_op(op: str) -> bool:
    return op in ALLOWED_OPS


def _operational(session: SessionLogic) -> bool:
    return session.state() in _OPERATIONAL_STATES


def command_allowed(
    *,
    op: str,
    session: SessionLogic,
    teleop_state: str | None,
    hitl_mode: str | None,
    align_status: str | None,
    leader_arms: dict[str, bool] | None = None,
    leader_arm_gate_enabled: bool = True,
    arm_status: dict | None = None,
) -> tuple[bool, str]:
    if not validate_op(op):
        return False, "未知命令，已拒绝"

    state = session.state()

    if op == "emergency_stop":
        return True, ""

    if not _operational(session):
        if state == SessionState.STOPPING:
            return False, "会话正在结束，请稍候"
        if state == SessionState.FAILED:
            return False, "会话启动失败，请重试或结束会话"
        return False, "会话尚未就绪，请等待启动完成"

    mode = session.mode()
    if mode is None:
        return False, "会话模式未知"

    if op in _LEADER_GATE_OPS:
        if not leader_arm_gate_enabled:
            return False, "单臂开关未启用"
        if mode != UiMode.teleop_record:
            return False, "当前为 DAgger 模式，无法开关小臂"
        arms = leader_arms or {}
        if arms.get("locked"):
            return False, "已进入同步/遥操，无法开关小臂"
        return True, ""

    if op in _TELEOP_OPS:
        if mode != UiMode.teleop_record:
            return False, "当前为 DAgger 模式，无法执行遥操命令"
    elif op in _DAGGER_OPS:
        if mode != UiMode.dagger:
            return False, "当前为遥操数采模式，无法执行接管/交还"

    arm_phase = (arm_status or {}).get("phase")

    if op in _ARM_OPS:
        if teleop_state in _TELEOP_ACTIVE:
            return False, "请先停止遥操，再拖拽或回 Home"
        if arm_phase in _ARM_BUSY_PHASES:
            return False, "从臂正在切换或回 Home，请稍候"
        if op == "drag_start" and arm_phase == "drag":
            return False, "已在拖拽模式"
        if op == "drag_stop" and arm_phase != "drag":
            return False, "当前不在拖拽模式"
        return True, ""

    if op == "start_policy":
        if mode != UiMode.dagger:
            return False, "仅 DAgger 模式可开始推理"
        if hitl_mode not in (None, "IDLE"):
            return False, "仅在 IDLE 时可开始推理"
        return True, ""

    if op == "return":
        if hitl_mode not in ("HUMAN", "HANDOVER_SYNC"):
            return False, "仅在同步或人工控制时可交还"
        return True, ""

    if op == "takeover":
        if hitl_mode != "AUTONOMOUS":
            return False, "仅在自主模式（AUTONOMOUS）时可接管同步"
        return True, ""

    if op == "enter_teleop":
        if hitl_mode != "HANDOVER_SYNC":
            return False, "请先点击「接管同步」进入对齐"
        if teleop_state != "SYNCED":
            return False, "请等待小臂同步完成（SYNCED）后再进入遥操"
        return True, ""

    if op == "switch_teleop":
        if teleop_state != "SYNCED":
            return False, "请先完成小臂同步（SYNCED）"
        return True, ""

    if op == "align_start":
        arms = leader_arms or {}
        if leader_arm_gate_enabled and not (
            arms.get("left_enabled", True) or arms.get("right_enabled", True)
        ):
            return False, "两侧小臂已关闭，无法对齐"
        if align_status == "ALIGNING":
            return False, "对齐正在进行中"
        if teleop_state != "SYNCED":
            return False, "请先完成小臂同步（SYNCED）"
        return True, ""

    if op == "align_cancel":
        if align_status != "ALIGNING":
            return False, "当前未在对齐中"
        return True, ""

    if op == "switch_sync":
        arms = leader_arms or {}
        if leader_arm_gate_enabled and not (
            arms.get("left_enabled", True) or arms.get("right_enabled", True)
        ):
            return False, "两侧小臂已关闭，无法同步"
        if teleop_state in _TELEOP_ACTIVE:
            return False, "遥操状态不允许再次同步"
        if arm_phase in ("drag", *_ARM_BUSY_PHASES):
            return False, "从臂拖拽/回 Home 中，请先结束拖拽并等待完成"
        return True, ""

    if op == "recorder_start" and state == SessionState.DEGRADED:
        return False, "系统降级，禁止新开录制"

    if op in _COMMON_OPS or op in _TELEOP_OPS or op in _DAGGER_OPS:
        return True, ""

    return False, "命令当前不可用"
