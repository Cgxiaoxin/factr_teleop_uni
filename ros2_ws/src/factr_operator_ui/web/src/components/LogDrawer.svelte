<script>
  import { createEventDispatcher } from 'svelte';
  import { fetchStepLogs } from '../lib/api.js';

  export let stepId = '';
  export let stepLabel = '';

  const dispatch = createEventDispatcher();

  let lines = [];
  let pinned = [];
  let loading = false;
  let error = '';

  $: if (stepId) {
    loadLogs(stepId);
  }

  $: clockLevel = pinned.some((l) => /ERROR|后果: .*拒收/.test(l))
    ? 'bad'
    : pinned.some((l) => /WARN|后果/.test(l))
      ? 'warn'
      : 'ok';

  async function loadLogs(id) {
    loading = true;
    error = '';
    try {
      ({ lines, pinned } = await fetchStepLogs(id));
    } catch (err) {
      error = err.message;
      lines = [];
      pinned = [];
    } finally {
      loading = false;
    }
  }

  function handleClose() {
    dispatch('close');
  }

  function handleBackdropClick(event) {
    if (event.target === event.currentTarget) {
      handleClose();
    }
  }
</script>

<div class="drawer-backdrop" on:click={handleBackdropClick} role="presentation">
  <aside class="log-drawer" aria-label="步骤日志">
    <header class="drawer-header">
      <h3 class="drawer-title">{stepLabel || stepId}</h3>
      <button type="button" class="btn btn-neutral drawer-close" on:click={handleClose}>
        关闭
      </button>
    </header>

    <div class="drawer-body">
      {#if pinned.length > 0}
        <section class="clock-sync-box clock-sync-{clockLevel}" aria-label="时钟对齐">
          <h4 class="clock-sync-title">时钟对齐</h4>
          <pre class="log-content mono">{pinned.join('\n')}</pre>
        </section>
      {/if}
      {#if loading}
        <p class="drawer-status">加载中…</p>
      {:else if error}
        <p class="drawer-error">{error}</p>
      {:else if lines.length === 0}
        <p class="drawer-status">暂无日志</p>
      {:else}
        <pre class="log-content mono">{lines.join('\n')}</pre>
      {/if}
    </div>
  </aside>
</div>
