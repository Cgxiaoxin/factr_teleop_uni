<script>
  import { createEventDispatcher } from 'svelte';
  import { postCommand } from '../lib/api.js';
  import { commandAllowed } from '../lib/commands.js';
  import SyncCoach from './SyncCoach.svelte';

  export let snapshot = null;

  const dispatch = createEventDispatcher();

  let busyOp = '';

  $: hitlMode = snapshot?.hitl?.mode;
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
  $: gateEnter = commandAllowed('enter_teleop', snapshot);
  $: gateReturn = commandAllowed('return', snapshot);
  $: pendingOp = snapshot?.pending_op;
  $: commandBusy = !!busyOp || !!pendingOp;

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
</script>

<h2 class="panel-title">DAgger 人机协同</h2>

<p class="hitl-display mono {hitlClass}">{hitlMode ?? '—'}</p>
{#if hitlSource}
  <p class="hitl-source mono">source: {hitlSource}</p>
{/if}
<p class="mono teleop-line">teleop: {teleopState ?? '—'}</p>

<div class="action-grid action-grid-dagger">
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
  <button
    type="button"
    class="btn btn-amber action-btn action-btn-large"
    disabled={!gateReturn.allowed || commandBusy}
    title={gateReturn.reason || '交还 → AUTONOMOUS'}
    on:click={() => run('return')}
  >
    交还策略
  </button>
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
  .hitl-source, .teleop-line {
    margin: 0 0 0.75rem;
    opacity: 0.8;
    font-size: 0.85rem;
  }
  .action-grid-dagger {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 0.5rem;
  }
  .action-btn-large {
    min-height: 2.75rem;
  }
</style>
