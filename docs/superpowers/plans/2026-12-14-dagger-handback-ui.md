# DAgger Hand-back / UI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Infer-only during HITL intervention, soft Hand-back status (10°), side display + one-click takeover UI, docs.

**Architecture:** Split `ModeGate` request vs apply; publish `/skye/policy_intention`; arbiter computes `/skye/handback_status`; Operator UI soft-warns and compresses flow.

**Tech Stack:** ROS 2 Python (`policy_mpc_client`, `hitl_dagger`), Svelte Operator UI, pytest.

## Global Constraints

- Soft warn only — never reject `return` for handback error.
- Threshold exactly 10 degrees per joint.
- No intention spring / no DAgger leader_arm_gate toggles.
- One conventional commit per task below.

---

### Task 1: Docs already written (spec + this plan)

**Files:**
- Create: `docs/superpowers/specs/2026-12-14-dagger-handback-ui-design.md`
- Create: `docs/superpowers/plans/2026-12-14-dagger-handback-ui.md`

- [ ] Commit docs only

```bash
git add docs/superpowers/specs/2026-12-14-dagger-handback-ui-design.md \
  docs/superpowers/plans/2026-12-14-dagger-handback-ui.md
git commit -m "$(cat <<'EOF'
docs: add DAgger handback/UI design and implementation plan

EOF
)"
```

---

### Task 2: ModeGate infer-only + policy_intention

**Files:**
- Modify: `ros2_ws/src/teleop_hitl/policy_mpc_client/policy_mpc_client/mode_gate.py`
- Modify: client loop / node that calls gate and publishes trajectory
- Modify: `ros2_ws/src/teleop_hitl/policy_mpc_client/test/test_mode_gate.py`
- Modify: `ros2_ws/src/teleop_hitl/policy_mpc_client/test/test_client_loop.py`

**Produces:**
- `ModeGate.requests_allowed()` true for AUTONOMOUS|HANDOVER_SYNC|HUMAN
- `ModeGate.apply_allowed()` true only for AUTONOMOUS
- Topic `/skye/policy_intention` (`sensor_msgs/JointState`)

- [ ] Update tests first (HUMAN: request yes, apply no)
- [ ] Implement gate + intention publish (no trajectory apply when gated)
- [ ] Run package tests
- [ ] Commit `feat(policy_mpc_client): infer-only during HITL intervention`

---

### Task 3: handback_gate + status topic

**Files:**
- Create: `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/handback_gate.py`
- Create: `ros2_ws/src/teleop_hitl/hitl_dagger/test/test_handback_gate.py`
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/control_arbiter_node.py`

**Produces:**
- Pure `evaluate_handback(...)` → dict matching design JSON
- `/skye/handback_status` published; `return` not blocked

- [ ] TDD handback_gate (10° threshold, missing intention)
- [ ] Wire arbiter subscribe intention + publish status
- [ ] Run hitl_dagger tests
- [ ] Commit `feat(hitl_dagger): publish soft handback status`

---

### Task 4: Operator UI handback soft warn

**Files:**
- Modify: `ros2_ws/src/factr_operator_ui/factr_operator_ui/ros_bridge.py`
- Modify: `ros2_ws/src/factr_operator_ui/factr_operator_ui/snapshot.py`
- Modify: `ros2_ws/src/factr_operator_ui/web/src/components/DaggerPanel.svelte`
- Modify/add tests under `ros2_ws/src/factr_operator_ui/test/`

**Produces:**
- snapshot.handback; panel shows ready/warn + over joints; return still allowed

- [ ] Bridge + snapshot
- [ ] DaggerPanel UI
- [ ] Tests + frontend build if required by package
- [ ] Commit `feat(operator-ui): soft handback warn with per-joint errors`

---

### Task 5: Side display, one-click flow, docs

**Files:**
- Modify: snapshot / App / DaggerPanel for `side`
- Modify: DaggerPanel one-click takeover→enter_teleop
- Modify: `docs/Operator_UI使用说明.md`
- Create: `docs/Dagger/failure_guided_collection.md`

- [ ] Expose side; show in panel
- [ ] takeover_and_enter_teleop behavior
- [ ] Docs (side config + failure-guided note + intention deferred)
- [ ] Commit `feat(operator-ui): dagger side display and one-click takeover`

---
