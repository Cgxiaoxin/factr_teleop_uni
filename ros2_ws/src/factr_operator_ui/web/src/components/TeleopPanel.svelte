<script>
  import { createEventDispatcher } from 'svelte';
  import { postCommand } from '../lib/api.js';
  import { commandAllowed } from '../lib/commands.js';
  import SyncCoach from './SyncCoach.svelte';

  export let snapshot = null;

  const dispatch = createEventDispatcher();

  let busyOp = '';

  $: teleopState = snapshot?.teleop?.state;
  $: leftEnabled = snapshot?.leader_arms?.left_enabled !== false;
  $: rightEnabled = snapshot?.leader_arms?.right_enabled !== false;
  $: gateLeft = commandAllowed(
    `leader_left_${leftEnabled ? 'off' : 'on'}`,
    snapshot,
  );
  $: gateRight = commandAllowed(
    `leader_right_${rightEnabled ? 'off' : 'on'}`,
    snapshot,
  );
  $: leaderGateUi = snapshot?.features?.leader_arm_gate !== false;
  $: arm = snapshot?.arm;
  $: armPhase = arm?.phase ?? 'idle';
  $: dragActive = armPhase === 'drag';
  $: homing = armPhase === 'homing';
  $: dragOp = dragActive ? 'drag_stop' : 'drag_start';
  $: gateDrag = commandAllowed(dragOp, snapshot);
  $: homePreset = arm?.home_preset ?? '';
  // 两个工位 × 上料/下料 = 4 个 Home 预设（与 bridge HOME_PRESETS 对应）。
  const HOME_GROUPS = [
    {
      id: 'left',
      title: '左侧工位',
      buttons: [
        { op: 'go_home_left_load', preset: 'left_load', label: '上料 Home', full: '左侧 · 上料 Home' },
        { op: 'go_home_left_unload', preset: 'left_unload', label: '下料 Home', full: '左侧 · 下料 Home' },
      ],
    },
    {
      id: 'right',
      title: '右侧工位',
      buttons: [
        { op: 'go_home_right_load', preset: 'right_load', label: '上料 Home', full: '右侧 · 上料 Home' },
        { op: 'go_home_right_unload', preset: 'right_unload', label: '下料 Home', full: '右侧 · 下料 Home' },
      ],
    },
  ];
  const HOME_BUTTONS = HOME_GROUPS.flatMap((g) => g.buttons);
  const HOME_LABELS = Object.fromEntries(HOME_BUTTONS.map((b) => [b.preset, b.full]));
  // While homing only the active preset's button stays enabled (acts as cancel).
  $: homeGates = Object.fromEntries(
    HOME_BUTTONS.map((btn) => [
      btn.op,
      homing
        ? homePreset === btn.preset
          ? { allowed: true, reason: '取消回 Home' }
          : { allowed: false, reason: '回 Home 进行中' }
        : commandAllowed(btn.op, snapshot),
    ]),
  );
  $: speedPct = Math.round((arm?.speed_scale ?? 0.08) * 100);
  $: armLine = armStatusLine(arm);
  $: pendingOp = snapshot?.pending_op;
  $: commandBusy = !!busyOp || !!pendingOp;

  const SYNC_BUTTON = { op: 'switch_sync', label: '同步', class: 'btn-primary' };
  const OTHER_BUTTONS = [
    { op: 'switch_teleop', label: '开启遥操', class: 'btn-primary' },
    { op: 'switch_stop', label: '停止遥操', class: 'btn-neutral' },
  ];
  const BUTTONS = [SYNC_BUTTON, ...OTHER_BUTTONS];

  $: buttonGates = Object.fromEntries(
    BUTTONS.map((btn) => [btn.op, commandAllowed(btn.op, snapshot)]),
  );

  function armStatusLine(a) {
    if (!a) return '从臂：等待状态…';
    switch (a.phase) {
      case 'drag':
        return '拖拽中：请把双臂拖到无碰撞位姿，再点「结束拖拽」';
      case 'switching':
        return a.message || '切换中…';
      case 'homing':
        return `回${HOME_LABELS[a.home_preset] ?? 'Home'} 中 ${Math.round((a.progress ?? 0) * 100)}% · 剩余约 ${a.eta_s ?? 0}s`;
      case 'done':
        return '已到达 Home，可进行小臂同步';
      case 'failed':
        return a.message || '操作失败';
      default:
        return a.message || '从臂：阻抗保持';
    }
  }

  async function toggleDrag() {
    if (commandBusy || !gateDrag.allowed) return;
    await runOp(dragOp);
  }

  async function goHome(btn) {
    if (commandBusy || !homeGates[btn.op].allowed) return;
    if (homing) {
      await runOp('stop_motion');
      return;
    }
    if (
      !confirm(
        `请确认双臂已处于无碰撞位姿。\n将以 ${speedPct}% 速度回到「${btn.full}」位姿（夹爪张开），\n运行中可点「取消」或急停。`,
      )
    ) {
      return;
    }
    await runOp(btn.op);
  }

  async function runOp(op) {
    busyOp = op;
    try {
      await postCommand(op);
    } catch (err) {
      const msg = err?.message || String(err);
      alert(msg);
      dispatch('error', msg);
    } finally {
      busyOp = '';
    }
  }

  async function run(op) {
    if (commandBusy) return;
    const gate = buttonGates[op] ?? commandAllowed(op, snapshot);
    if (!gate.allowed) return;

    busyOp = op;
    try {
      await postCommand(op);
    } catch (err) {
      dispatch('error', err.message);
    } finally {
      busyOp = '';
    }
  }

  async function toggleSide(side) {
    if (commandBusy) return;
    const enabled = snapshot?.leader_arms?.[`${side}_enabled`] !== false;
    const op = enabled ? `leader_${side}_off` : `leader_${side}_on`;
    const gate = commandAllowed(op, snapshot);
    if (!gate.allowed) return;
    if (enabled && !confirm('请托住该侧小臂，去使能后会下落。确认关闭？')) return;

    busyOp = op;
    try {
      await postCommand(op);
    } catch (err) {
      const msg = err?.message || String(err);
      alert(msg);
      dispatch('error', msg);
    } finally {
      busyOp = '';
    }
  }
</script>

<h2 class="panel-title panel-heading">双臂遥操</h2>

<p class="panel-heading status-line">
  遥操状态{#if teleopState}<span class="status-value mono">{teleopState}</span>{/if}
</p>

<div class="prepare-block">
  <div class="prepare-row prepare-row-single">
    <button
      type="button"
      class="btn btn-neutral action-btn"
      class:btn-amber={dragActive}
      disabled={!gateDrag.allowed || commandBusy}
      title={gateDrag.reason || (dragActive ? '结束拖拽' : '进入拖拽')}
      on:click={toggleDrag}
    >
      {dragActive ? '结束拖拽' : '拖拽'}
    </button>
  </div>
  <div class="home-block">
    <p class="home-title panel-heading">回 Home</p>
    <div class="home-groups">
      {#each HOME_GROUPS as group (group.id)}
        <div class="home-group">
          <span class="home-group-title panel-heading">{group.title}</span>
          <div class="home-group-btns">
            {#each group.buttons as btn (btn.op)}
              {@const active = homing && homePreset === btn.preset}
              <button
                type="button"
                class="btn action-btn {active ? 'btn-amber' : 'btn-neutral'}"
                disabled={!homeGates[btn.op].allowed || commandBusy}
                title={homeGates[btn.op].reason || `${btn.full}（${speedPct}% 速度）`}
                on:click={() => goHome(btn)}
              >
                {active ? `取消${btn.label}` : btn.label}
              </button>
            {/each}
          </div>
        </div>
      {/each}
    </div>
  </div>
  {#if homing}
    <progress class="home-progress" max="1" value={arm?.progress ?? 0}></progress>
  {/if}
  <p class="mono prepare-status" class:prepare-failed={armPhase === 'failed'}>
    {armLine}
  </p>
</div>

<div class="action-grid">
  <button
    type="button"
    class="btn {SYNC_BUTTON.class} action-btn"
    disabled={!buttonGates[SYNC_BUTTON.op]?.allowed || commandBusy}
    title={buttonGates[SYNC_BUTTON.op]?.reason || SYNC_BUTTON.label}
    on:click={() => run(SYNC_BUTTON.op)}
  >
    {SYNC_BUTTON.label}
  </button>
  {#if leaderGateUi}
    <div class="leader-gate-block">
      <div class="leader-gate-row">
        <button
          type="button"
          class="btn btn-neutral action-btn"
          class:btn-amber={!leftEnabled}
          disabled={!gateLeft.allowed || !!snapshot?.leader_arms?.locked || commandBusy}
          title={gateLeft.reason || (leftEnabled ? '关左臂' : '开左臂')}
          on:click={() => toggleSide('left')}
        >
          {leftEnabled ? '关左臂' : '开左臂'}
        </button>
        <button
          type="button"
          class="btn btn-neutral action-btn"
          class:btn-amber={!rightEnabled}
          disabled={!gateRight.allowed || !!snapshot?.leader_arms?.locked || commandBusy}
          title={gateRight.reason || (rightEnabled ? '关右臂' : '开右臂')}
          on:click={() => toggleSide('right')}
        >
          {rightEnabled ? '关右臂' : '开右臂'}
        </button>
      </div>
      <p class="mono leader-gate-status">
        小臂：左{leftEnabled ? '开' : '关'} · 右{rightEnabled ? '开' : '关'}
      </p>
    </div>
  {/if}
  <div class="sync-coach-slot">
    <SyncCoach coach={snapshot?.sync_coach} enterLabel="开遥操" />
  </div>
  {#each OTHER_BUTTONS as btn (btn.op)}
    <button
      type="button"
      class="btn {btn.class} action-btn"
      disabled={!buttonGates[btn.op]?.allowed || commandBusy}
      title={buttonGates[btn.op]?.reason || btn.label}
      on:click={() => run(btn.op)}
    >
      {btn.label}
    </button>
  {/each}
</div>

<style>
  .prepare-block {
    margin-top: 0.65rem;
  }
  .prepare-row {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 0.5rem;
  }
  .prepare-row-single {
    grid-template-columns: 1fr;
  }
  .home-block {
    margin-top: 0.65rem;
  }
  /* 面板内各级小标题统一：双臂遥操 / 遥操状态 / 回 Home / 左侧工位 */
  .panel-heading {
    font-family: inherit;
    font-size: 0.9rem;
    font-weight: 600;
    letter-spacing: 0.01em;
    color: var(--ink-muted);
  }
  .status-line {
    margin: 0 0 0.65rem;
  }
  .status-value {
    margin-left: 0.6rem;
    color: var(--ink);
  }
  .home-title {
    margin: 0 0 0.35rem;
  }
  .home-groups {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 0.5rem;
  }
  .home-group {
    border-left: 2px solid var(--accent);
    padding-left: 0.5rem;
    min-width: 0;
  }
  .home-group-title {
    display: block;
    margin-bottom: 0.3rem;
  }
  .home-group-btns :global(.btn) {
    font-size: 0.95rem;
    padding: 0.55rem 0.9rem;
  }
  .home-group-btns {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 0.4rem;
  }
  .home-progress {
    width: 100%;
    margin-top: 0.4rem;
  }
  .prepare-status {
    margin: 0.35rem 0 0;
    opacity: 0.85;
    font-size: 0.85rem;
  }
  .prepare-failed {
    color: var(--danger, #b3261e);
    opacity: 1;
  }
  .leader-gate-block,
  .sync-coach-slot {
    grid-column: 1 / -1;
  }
  .leader-gate-row {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 0.5rem;
  }
  .leader-gate-status {
    margin: 0.35rem 0 0;
    opacity: 0.8;
    font-size: 0.85rem;
  }
</style>
