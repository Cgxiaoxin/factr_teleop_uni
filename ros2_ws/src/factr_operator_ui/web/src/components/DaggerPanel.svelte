<script>
  import { createEventDispatcher } from 'svelte';
  import { postCommand } from '../lib/api.js';
  import { commandAllowed } from '../lib/commands.js';
  import SyncCoach from './SyncCoach.svelte';

  export let snapshot = null;

  const dispatch = createEventDispatcher();

  let busyOp = '';
  let latestSnapshot = null;

  const TAKEOVER_ENTER_TIMEOUT_MS = 40_000;
  const SNAPSHOT_POLL_MS = 250;

  $: latestSnapshot = snapshot;

  $: hitlMode = snapshot?.hitl?.mode;
  $: configuredSide = snapshot?.side ?? snapshot?.session?.side;
  $: hitlSource = snapshot?.hitl?.source;
  $: teleopState = snapshot?.teleop?.state;
  $: hitlClass = hitlModeClass(hitlMode);

  function hitlModeClass(mode) {
    if (mode === 'HUMAN') return 'hitl-human';
    if (mode === 'HANDOVER_SYNC') return 'hitl-sync';
    if (mode === 'AUTONOMOUS') return 'hitl-auto';
    if (mode === 'IDLE') return 'hitl-idle';
    return 'hitl-unknown';
  }

  $: gateStart = commandAllowed('start_policy', snapshot);
  $: gateTakeover = commandAllowed('takeover', snapshot);
  $: gateTakeoverEnter = commandAllowed('takeover_and_enter', snapshot);
  $: gateEnter = commandAllowed('enter_teleop', snapshot);
  $: gateReturn = commandAllowed('return', snapshot);
  $: pendingOp = snapshot?.pending_op;
  $: commandBusy = !!busyOp || !!pendingOp;
  $: handback = snapshot?.handback;
  $: showHandback =
    !!handback && (hitlMode === 'HUMAN' || hitlMode === 'HANDOVER_SYNC');
  $: handbackOk = !!handback?.ready && !!handback?.tracking_ok;
  $: overJoints = (handback?.joints ?? []).filter((j) => j.over);

  const RAD_TO_DEG = 180 / Math.PI;

  function formatJointErr(errRad) {
    const sign = errRad >= 0 ? '+' : '';
    const deg = errRad * RAD_TO_DEG;
    const degSign = deg >= 0 ? '+' : '';
    return `${sign}${errRad.toFixed(3)}rad (${degSign}${deg.toFixed(1)}°)`;
  }

  async function run(op) {
    const gate = commandAllowed(op, snapshot);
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

  function readyForEnterTeleop(snap) {
    if (!snap) return false;
    return commandAllowed('enter_teleop', snap).allowed;
  }

  function sleep(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  async function waitForSyncedAfterTakeover() {
    const deadline = Date.now() + TAKEOVER_ENTER_TIMEOUT_MS;
    while (Date.now() < deadline) {
      if (readyForEnterTeleop(latestSnapshot)) {
        return true;
      }
      await sleep(SNAPSHOT_POLL_MS);
    }
    return false;
  }

  async function runTakeoverAndEnterTeleop() {
    if (!gateTakeoverEnter.allowed || commandBusy) return;

    busyOp = 'takeover_and_enter';
    try {
      await postCommand('takeover');
      const synced = await waitForSyncedAfterTakeover();
      if (!synced) {
        dispatch(
          'error',
          '接管后等待小臂同步（SYNCED）超时，请手动点「进入遥操」或重试',
        );
        return;
      }
      await postCommand('enter_teleop');
    } catch (err) {
      dispatch('error', err.message);
    } finally {
      busyOp = '';
    }
  }
</script>

<h2 class="panel-title">DAgger 人机协同</h2>

<p class="hitl-display mono {hitlClass}">{hitlMode ?? '—'}</p>
{#if hitlSource}
  <p class="hitl-source mono">source: {hitlSource}</p>
{/if}
<p class="mono teleop-line">teleop: {teleopState ?? '—'}</p>
<p class="mono side-line">当前侧: {configuredSide ?? '—'}</p>

<div class="action-grid action-grid-dagger">
  <button
    type="button"
    class="btn btn-primary action-btn action-btn-large takeover-enter-btn"
    disabled={!gateTakeoverEnter.allowed || commandBusy}
    title={gateTakeoverEnter.reason || '接管同步并等待 SYNCED 后自动进入遥操'}
    on:click={runTakeoverAndEnterTeleop}
  >
    接管并进入遥操
  </button>
  <button
    type="button"
    class="btn btn-primary action-btn action-btn-large"
    disabled={!gateStart.allowed || commandBusy}
    title={gateStart.reason || 'IDLE → AUTONOMOUS'}
    on:click={() => run('start_policy')}
  >
    开始推理
  </button>
  <button
    type="button"
    class="btn btn-primary action-btn action-btn-large"
    disabled={!gateTakeover.allowed || commandBusy}
    title={gateTakeover.reason || 'AUTONOMOUS → HANDOVER_SYNC'}
    on:click={() => run('takeover')}
  >
    接管同步
  </button>
  <button
    type="button"
    class="btn btn-primary action-btn action-btn-large"
    disabled={!gateEnter.allowed || commandBusy}
    title={gateEnter.reason || 'HANDOVER_SYNC → HUMAN'}
    on:click={() => run('enter_teleop')}
  >
    进入遥操
  </button>
  <div class="return-block">
    {#if showHandback}
      <p
        class="handback-status mono"
        class:handback-ok={handbackOk}
        class:handback-warn={!handbackOk}
      >
        {handbackOk ? '可交还' : '偏差偏大'}
      </p>
      {#if !handbackOk && overJoints.length}
        <ul class="handback-joints mono">
          {#each overJoints as joint (joint.name)}
            <li>{joint.name}: {formatJointErr(joint.err_rad)}</li>
          {/each}
        </ul>
      {/if}
      {#if !handbackOk && !handback.tracking_ok}
        <p class="handback-note mono">从臂跟踪偏差过大</p>
      {/if}
    {/if}
    <button
      type="button"
      class="btn btn-amber action-btn action-btn-large return-btn"
      disabled={!gateReturn.allowed || commandBusy}
      title={gateReturn.reason || '交还 → AUTONOMOUS'}
      on:click={() => run('return')}
    >
      交还策略
    </button>
  </div>
</div>
<SyncCoach coach={snapshot?.sync_coach} enterLabel="进入遥操" />

<style>
  .hitl-display {
    font-size: 1.4rem;
    margin: 0.25rem 0;
  }
  .hitl-auto { color: #3d9a5f; }
  .hitl-sync { color: #c48a2a; }
  .hitl-human { color: #3b7ddd; }
  .hitl-idle { color: #888; }
  .hitl-source, .teleop-line, .side-line {
    margin: 0 0 0.75rem;
    opacity: 0.8;
    font-size: 0.85rem;
  }
  .takeover-enter-btn {
    grid-column: 1 / -1;
  }
  .action-grid-dagger {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 0.5rem;
  }
  .action-btn-large {
    min-height: 2.75rem;
  }
  .return-block {
    grid-column: 1 / -1;
    display: flex;
    flex-direction: column;
    gap: 0.35rem;
  }
  .return-btn {
    width: 100%;
  }
  .handback-status {
    margin: 0;
    font-size: 0.95rem;
    font-weight: 600;
  }
  .handback-ok { color: #3d9a5f; }
  .handback-warn { color: #c48a2a; }
  .handback-joints {
    margin: 0;
    padding-left: 1.1rem;
    font-size: 0.8rem;
    opacity: 0.9;
  }
  .handback-note {
    margin: 0;
    font-size: 0.8rem;
    opacity: 0.85;
    color: #c48a2a;
  }
</style>
