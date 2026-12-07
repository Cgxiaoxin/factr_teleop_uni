/** Startup + runtime step definitions. */

export const TELEOP_STEPS = [
  { id: 'precheck', label: '预检' },
  { id: 'thor_bringup', label: '运控基座', logId: 'thor_bringup' },
  { id: 'teleop', label: '本机 Teleop', logId: 'teleop' },
  { id: 'prepare', label: '拖拽 / 回 Home', optional: true },
  { id: 'sync', label: '小臂同步' },
  { id: 'teleop_run', label: '遥操' },
];

export const DAGGER_STEPS = [
  { id: 'precheck', label: '预检' },
  { id: 'thor_bringup', label: '运控基座', logId: 'thor_bringup' },
  { id: 'hitl', label: 'HITL 栈', logId: 'hitl' },
  { id: 'leaders', label: 'PC Leaders', logId: 'leaders' },
  { id: 'control', label: '控制权' },
];

const PLAYBOOK_IDS = {
  teleop_record: ['thor_bringup', 'teleop'],
  dagger: ['thor_bringup', 'hitl', 'leaders'],
};

export function stepsForMode(mode) {
  if (mode === 'dagger') return DAGGER_STEPS;
  return TELEOP_STEPS;
}

export function stepStatus(step, ctx) {
  const {
    sessionState,
    currentStepId,
    teleopState,
    hitlMode,
    health,
    armPhase,
    homed,
  } = ctx;

  if (sessionState === 'IDLE') return 'pending';

  if (step.id === 'precheck') {
    if (sessionState === 'PRECHECK') return 'active';
    if (['STARTING', 'READY', 'RUNNING', 'DEGRADED'].includes(sessionState)) {
      return 'done';
    }
    return 'pending';
  }

  const playbookIds = PLAYBOOK_IDS[ctx.mode] ?? PLAYBOOK_IDS.teleop_record;
  const playbookIndex = playbookIds.indexOf(step.logId ?? step.id);
  const isPlaybookStep = playbookIndex >= 0;

  if (isPlaybookStep) {
    if (['FAILED', 'STOPPING'].includes(sessionState)) {
      if (sessionState === 'FAILED' && currentStepId === step.logId) return 'active';
      if (playbookIds.indexOf(currentStepId) > playbookIndex) return 'done';
      if (playbookIds.indexOf(currentStepId) === playbookIndex && sessionState === 'FAILED') {
        return 'active';
      }
      return sessionState === 'STOPPING' ? 'done' : 'pending';
    }

    if (sessionState === 'STARTING') {
      const curIdx = playbookIds.indexOf(currentStepId);
      if (curIdx < 0) return 'pending';
      if (playbookIndex < curIdx) return 'done';
      if (playbookIndex === curIdx) return 'active';
      return 'pending';
    }

    if (['READY', 'RUNNING', 'DEGRADED'].includes(sessionState)) {
      if (step.optional && step.logId && health && health[step.logId] === false) {
        return 'skipped';
      }
      return 'done';
    }
    return 'pending';
  }

  if (!['READY', 'RUNNING', 'DEGRADED'].includes(sessionState)) {
    return 'pending';
  }

  if (step.id === 'prepare') {
    if (['drag', 'switching', 'homing'].includes(armPhase)) return 'active';
    if (homed) return 'done';
    if (['TELEOP_SYNCING', 'SYNCED', 'TELEOP'].includes(teleopState)) return 'skipped';
    return 'pending';
  }

  if (step.id === 'sync') {
    if (teleopState === 'TELEOP_SYNCING') return 'active';
    if (['SYNCED', 'TELEOP'].includes(teleopState)) return 'done';
    return 'pending';
  }

  if (step.id === 'teleop_run') {
    if (teleopState === 'TELEOP') return 'done';
    if (teleopState === 'SYNCED') return 'active';
    return 'pending';
  }

  if (step.id === 'control') {
    if (hitlMode === 'IDLE') return 'pending';
    if (hitlMode === 'HANDOVER_SYNC') return 'active';
    if (['HUMAN', 'AUTONOMOUS'].includes(hitlMode)) return 'done';
    return 'pending';
  }

  return 'pending';
}
