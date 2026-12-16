/** Mirror backend command_allowed for UI button disable states. */

const OPERATIONAL_STATES = ['READY', 'RUNNING', 'DEGRADED'];
const HOME_OPS = [
  'go_home_left_load',
  'go_home_left_unload',
  'go_home_right_load',
  'go_home_right_unload',
];
const ARM_OPS = ['drag_start', 'drag_stop', ...HOME_OPS];
const TELEOP_OPS = [
  'switch_sync',
  'switch_teleop',
  'switch_stop',
  ...ARM_OPS,
];
const TELEOP_ACTIVE = ['TELEOP_SYNCING', 'SYNCED', 'TELEOP'];
const ARM_BUSY_PHASES = ['switching', 'homing'];
const DAGGER_OPS = ['start_policy', 'takeover', 'enter_teleop', 'return'];

export function commandAllowed(op, snapshot) {
  if (!snapshot) {
    return { allowed: false, reason: '未连接' };
  }

  const session = snapshot.session ?? {};
  const state = session.state ?? 'IDLE';
  const mode = session.mode;
  const teleopState = snapshot.teleop?.state;
  const hitlMode = snapshot.hitl?.mode;
  const armPhase = snapshot.arm?.phase;
  if (op === 'emergency_stop') {
    return { allowed: true, reason: '' };
  }

  if (snapshot.pending_op) {
    return { allowed: false, reason: `等待命令确认：${snapshot.pending_op}` };
  }

  if (!OPERATIONAL_STATES.includes(state)) {
    if (state === 'STOPPING') {
      return { allowed: false, reason: '会话正在结束，请稍候' };
    }
    if (state === 'FAILED') {
      return { allowed: false, reason: '会话启动失败，请重试或结束会话' };
    }
    return { allowed: false, reason: '会话尚未就绪，请等待启动完成' };
  }

  if (!mode) {
    return { allowed: false, reason: '会话模式未知' };
  }

  if (op.startsWith('leader_')) {
    if (snapshot.features?.leader_arm_gate === false) {
      return { allowed: false, reason: '单臂开关未启用' };
    }
    if (mode !== 'teleop_record') {
      return { allowed: false, reason: '当前为 DAgger 模式，无法开关小臂' };
    }
    if (snapshot.leader_arms?.locked) {
      return { allowed: false, reason: '已进入同步/遥操，无法开关小臂' };
    }
    return { allowed: true, reason: '' };
  }

  if (TELEOP_OPS.includes(op) && mode !== 'teleop_record') {
    return { allowed: false, reason: '当前为 DAgger 模式，无法执行遥操命令' };
  }
  if (DAGGER_OPS.includes(op) && mode !== 'dagger') {
    return { allowed: false, reason: '当前为遥操模式，无法执行 DAgger 命令' };
  }

  if (ARM_OPS.includes(op)) {
    if (TELEOP_ACTIVE.includes(teleopState)) {
      return { allowed: false, reason: '请先停止遥操，再拖拽或回 Home' };
    }
    if (ARM_BUSY_PHASES.includes(armPhase)) {
      return { allowed: false, reason: '从臂正在切换或回 Home，请稍候' };
    }
    if (op === 'drag_start' && armPhase === 'drag') {
      return { allowed: false, reason: '已在拖拽模式' };
    }
    if (op === 'drag_stop' && armPhase !== 'drag') {
      return { allowed: false, reason: '当前不在拖拽模式' };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'start_policy') {
    if (hitlMode && hitlMode !== 'IDLE') {
      return { allowed: false, reason: '仅在 IDLE 时可开始推理' };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'return') {
    if (hitlMode !== 'HUMAN' && hitlMode !== 'HANDOVER_SYNC') {
      return { allowed: false, reason: '仅在同步或人工控制时可交还' };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'takeover' || op === 'takeover_and_enter') {
    if (hitlMode !== 'AUTONOMOUS') {
      const label =
        op === 'takeover_and_enter' ? '可一键接管并进入遥操' : '可接管同步';
      return { allowed: false, reason: `仅在自主模式（AUTONOMOUS）时${label}` };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'enter_teleop') {
    if (hitlMode !== 'HANDOVER_SYNC') {
      return { allowed: false, reason: '请先点击「接管同步」进入对齐' };
    }
    if (teleopState !== 'SYNCED') {
      return { allowed: false, reason: '请等待小臂同步完成（SYNCED）后再进入遥操' };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'switch_teleop') {
    if (teleopState !== 'SYNCED') {
      return { allowed: false, reason: '请先完成小臂同步（SYNCED）' };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'switch_sync') {
    if (snapshot.features?.leader_arm_gate !== false) {
      const arms = snapshot.leader_arms;
      const anyEnabled =
        arms?.left_enabled !== false || arms?.right_enabled !== false;
      if (arms && !anyEnabled) {
        return { allowed: false, reason: '两侧小臂已关闭，无法同步' };
      }
    }
    if (TELEOP_ACTIVE.includes(teleopState)) {
      return { allowed: false, reason: '遥操状态不允许再次同步' };
    }
    if (armPhase === 'drag' || ARM_BUSY_PHASES.includes(armPhase)) {
      return { allowed: false, reason: '从臂拖拽/回 Home 中，请先结束拖拽并等待完成' };
    }
    return { allowed: true, reason: '' };
  }

  if (op === 'recorder_start' && state === 'DEGRADED') {
    return { allowed: false, reason: '系统降级，禁止新开录制' };
  }

  if (op === 'recorder_start' && snapshot.recording?.active) {
    return { allowed: false, reason: '已在录制中' };
  }

  if (op === 'recorder_stop' && !snapshot.recording?.active) {
    return { allowed: false, reason: '当前未在录制' };
  }

  return { allowed: true, reason: '' };
}
