"""Chinese next-step hints for the FACTR operator UI."""

from __future__ import annotations

from factr_operator_ui.session_state import SessionLogic, SessionState, UiMode


def next_hint(
    *,
    session: SessionLogic,
    teleop_state: str | None,
    hitl_mode: str | None,
    align_status: str | None,
) -> str:
    state = session.state()
    mode = session.mode()

    if state == SessionState.IDLE:
        return "选择机台（THOR / ORIN）与模式后启动会话"

    if state == SessionState.PRECHECK:
        return "正在进行预检（清理残留 / ping / SSH），请稍候…"

    if state == SessionState.STARTING:
        return "正在启动子系统，请等待全部步骤就绪"

    if state == SessionState.FAILED:
        return "启动失败：可重试当前步骤或结束会话"

    if state == SessionState.STOPPING:
        return "正在有序结束会话，请托住小臂"

    if state == SessionState.DEGRADED:
        return "系统降级：请检查健康状态后结束会话"

    if mode == UiMode.dagger:
        if hitl_mode in (None, "IDLE"):
            return "会话就绪：点击「开始推理」进入 AUTONOMOUS"
        if hitl_mode == "AUTONOMOUS":
            return "策略运行中；需要干预时点「接管同步」"
        if hitl_mode == "HANDOVER_SYNC":
            if teleop_state == "SYNCED":
                return "同步完成，确认姿态后点击「进入遥操」"
            return "接管同步中：小臂正在跟大臂，请等待 SYNCED"
        if hitl_mode == "HUMAN":
            return "人工遥操中；完成后点「交还策略」回到 AUTONOMOUS"
        if hitl_mode == "FAULT":
            return "同步故障：可交还策略或结束会话后重试"
        return "等待控制模式更新"

    if mode == UiMode.teleop_record:
        if teleop_state in (None, "IDLE"):
            return "可选关单侧小臂，然后点击「同步」"
        if teleop_state == "TELEOP_SYNCING":
            return "小臂同步中，请保持静止"
        if teleop_state == "SYNCED":
            return "同步完成，可开启遥操"
        if teleop_state == "TELEOP":
            return "遥操已开启；结束前先「停止遥操」再「结束会话」"
        return "等待遥操状态更新"

    return "会话就绪，请按左侧步骤操作"
