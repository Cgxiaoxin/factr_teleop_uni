# DAgger Hand-back / 单臂 / UI 优化 — Design

**Date:** 2026-12-14  
**Status:** approved for implementation

## Goal

Improve HITL DAgger hand-back smoothness and operator UX without intention-spring force feedback:

1. During `HANDOVER_SYNC` / `HUMAN`, policy keeps **inferring** but does **not** apply trajectory.
2. Soft Hand-back gate: show per-joint error vs live \(q_\pi\); warn above **10°/joint**; never block `return`.
3. Single-arm via launch `side:=` from Operator UI `default.yaml` (display only in DAgger UI).
4. Compress takeover → enter_teleop flow in UI.

## Non-goals

- Intention spring / contact force reflection on FACTR leaders.
- Runtime `leader_left_off` / `leader_right_off` inside DAgger mode.
- Dual-launched per-arm command-source split (only-correct-one-arm while both leaders up).
- Failure-guided collection automation (doc note only for data team).

## Control flow

```text
AUTONOMOUS: infer + apply /control/trajectory
takeover → HANDOVER_SYNC / HUMAN:
  infer continues → publish /skye/policy_intention (JointState)
  do NOT apply trajectory
  arbiter publishes /skye/handback_status (JSON String)
return → AUTONOMOUS: apply resumes
```

### Error definition

Follower joint space:

- Primary: \(e_i = q_{\mathrm{cmd},i} - q_{\pi,i}\)
- Secondary tracking check: \(|q_{\mathrm{follower},i} - q_{\mathrm{cmd},i}|\) → `tracking_ok`
- Threshold: `10°` = `math.radians(10)` per joint
- Soft: `return` always accepted when mode allows; UI shows ready vs warn

### Topics

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/skye/policy_intention` | `sensor_msgs/JointState` | `policy_mpc_client` | follower names + positions |
| `/skye/handback_status` | `std_msgs/String` (JSON) | `control_arbiter` | ready, joints, tracking_ok |

### `handback_status` JSON shape

```json
{
  "ready": true,
  "threshold_rad": 0.174532925,
  "max_abs_err": 0.05,
  "tracking_ok": true,
  "reason": "",
  "joints": [
    {"name": "R_joint1", "err_rad": 0.02, "over": false}
  ]
}
```

Missing intention → `ready=false`, `reason="no_policy_intention"`.

## ModeGate change

- `apply_allowed`: only `AUTONOMOUS`
- `requests_allowed`: `AUTONOMOUS | HANDOVER_SYNC | HUMAN`

## Single-arm

- Config: `ros2_ws/src/factr_operator_ui/config/default.yaml` → `side: dual|left|right`
- Playbook already exports `SIDE` into `start_dagger_local.sh`
- UI shows current side; no arm-gate toggles in DAgger mode

## UI

- DAgger panel: handback banner + over-threshold joint list (`±X.XXXrad (Y°)`); return remains clickable
- New action: takeover-and-enter-teleop (takeover, wait SYNCED, auto `enter_teleop`, timeout message)
- Snapshot fields: `handback`, `session.side` (or equivalent from config)

## Performance

- Infer-only must not publish `/control/trajectory` while HUMAN
- Intention / handback are low-rate status streams
- Prefer `side:=` for resource savings vs runtime disable

## Deferred

- Intention spring \(\tau_\pi = -Ke - D\dot e\) on leaders
- Failure-guided collection playbooks (see `docs/Dagger/failure_guided_collection.md`)
