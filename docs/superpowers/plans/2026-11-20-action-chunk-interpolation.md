# Action Chunk Time Interpolation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace 30 Hz ZOH stair-steps with time-based linear interpolation of policy action chunks inside `wbc_robot_bridge` at 125 Hz, and align Path A absolute wiring with docs (follower-space chunk forward).

**Architecture:** Pure `sample(chunk, t0, hz, now)` in bridge; arbiter keeps mode/freshness/rebase then forwards `PolicyActionChunk` to bridge; Path B single-pose `/follower/*/command_absolute` stays ZOH until separately proven insufficient; gripper and WBC params untouched.

**Tech Stack:** ROS 2 Humble, Python 3, pytest, existing `hitl_dagger` + `wbc_robot_bridge` packages.

**Spec:** `docs/superpowers/specs/2026-11-20-action-chunk-interpolation-design.md`

## Global Constraints

- Do not change gripper path or WBC lowpass/OTG parameters.
- Velocity semantics stay on chunk `dt` (`hz = 1/dt`); do not redefine step size.
- Hard limits: **clamp**; adjacent-step `|Δ| > max_delta_per_cycle`: **reject chunk**.
- Sample with `time.monotonic()`; do not apply `max_delta` per 125 Hz tick.
- Path B remains latest-point ZOH (user will bench separately).
- Prefer docs topics: follower-space; stop primary `/leader/*/command_abs` abs stream.
- Feature flag for rollback: `interpolate_action_chunk`.
- Do not commit unless the user asks.

---

## File map

| File | Role |
|------|------|
| `ros2_ws/src/followers/wbc_robot_bridge/wbc_robot_bridge/chunk_interpolator.py` | Pure validate + `sample_arm` / `sample_dual` |
| `ros2_ws/src/followers/wbc_robot_bridge/test/test_chunk_interpolator.py` | Unit tests for sampling & validation |
| `ros2_ws/src/followers/wbc_robot_bridge/wbc_robot_bridge/bridge_node.py` | Subscribe chunk topic; tick samples; flag |
| `ros2_ws/src/followers/wbc_robot_bridge/config/wbc_robot_bridge.yaml` | New params |
| `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/control_arbiter_node.py` | Forward chunk; fix abs topic path |
| `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/episode_recorder_node.py` | Topic list update if needed |
| `ros2_ws/src/teleop_hitl/hitl_dagger/test/test_control_arbiter_node.py` | Adjust expectations |
| `docs/design/dagger_port.md` | Document chunk topic + interp |

---

### Task 1: Pure chunk interpolator + unit tests (TDD)

**Files:**
- Create: `ros2_ws/src/followers/wbc_robot_bridge/wbc_robot_bridge/chunk_interpolator.py`
- Create: `ros2_ws/src/followers/wbc_robot_bridge/test/test_chunk_interpolator.py`

**Interfaces:**
- Produces:
  - `sample_arm(knots: Sequence[float], t0: float, hz: float, now: float, dof: int = 7) -> tuple[float, ...]`
  - `prepare_chunk(left, right, *, chunk_size, dt, minimum_l, maximum_l, minimum_r, maximum_r, max_delta) -> PreparedChunk | None` (clamp limits; reject on bad size / non-finite / adjacent Δ)
  - `PreparedChunk` dataclass: `left`, `right`, `t0_mono`, `hz`, `H`

- [ ] **Step 1: Write failing tests** covering:
  1. Constant-slope chunk → nearly constant velocity when sampled at 125 Hz
  2. `now <= t0` → first knot; past horizon → last knot
  3. New chunk replacement discontinuity (document; no blend)
  4. Same `q(t)` on 125 Hz vs 20 Hz sample grids
  5. Expired mid-chunk start via `x=(now-t0)*hz`
  6. Limit clamp on knots; adjacent Δ over max → `prepare_chunk` returns `None`

- [ ] **Step 2: Run tests — expect FAIL** (module missing)

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
python -m pytest src/followers/wbc_robot_bridge/test/test_chunk_interpolator.py -v
```

- [ ] **Step 3: Implement `chunk_interpolator.py`** with the linear formula from the spec; clamp-then-Δ-check in `prepare_chunk`.

- [ ] **Step 4: Run tests — expect PASS**

- [ ] **Step 5: Do not commit unless user asks**

---

### Task 2: Bridge holds chunk and samples at 125 Hz

**Files:**
- Modify: `ros2_ws/src/followers/wbc_robot_bridge/wbc_robot_bridge/bridge_node.py`
- Modify: `ros2_ws/src/followers/wbc_robot_bridge/config/wbc_robot_bridge.yaml`
- Modify: `ros2_ws/src/followers/wbc_robot_bridge/test/test_bridge_ros_smoke.py` (minimal; mock chunk if feasible)
- Consumes: Task 1 APIs

**Params to add:**
- `interpolate_action_chunk` (bool, default `true` after smoke; ship first as `false` if safer — **default `true` once unit+smoke green**)
- `policy_chunk_topic` (string, default `/follower/policy_action_chunk`)

**Behavior:**
- Subscribe `PolicyActionChunk` on `policy_chunk_topic` when flag on (dependency: `hitl_dagger` msg — bridge package may need exec/depend on `hitl_dagger`; if that coupling is undesirable, accept a duplicated thin msg or keep subscription optional via try-import). **Preferred:** add `hitl_dagger` to bridge `package.xml` / `setup.py` depend, matching Phase-2 HITL already in-tree.
- On message: convert stamp → `t0_mono` (§8); `prepare_chunk`; store active trajectory; clear/replace.
- `_tick`: if active chunk, `now=time.monotonic()`, sample both arms into `_pending`, refresh `_last_cmd_time`, publish JointCommand as today.
- Path B `_on_absolute_command` unchanged ZOH when no chunk / or when single-pose updates `_pending` and clears chunk for that stream policy: **if absolute JointState arrives, clear active chunk for those arms** (avoid dual writers fighting) — document in code comment.
- Hold services: clear active chunk + existing `_pending`.

- [ ] **Step 1: Wire params + subscription + tick sample path**
- [ ] **Step 2: Run bridge unit/smoke tests**

```bash
python -m pytest src/followers/wbc_robot_bridge/test -v
```

- [ ] **Step 3: Do not commit unless user asks**

---

### Task 3: Arbiter forwards chunk; fix absolute topic to docs

**Files:**
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/control_arbiter_node.py`
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/test/test_control_arbiter_node.py`
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/episode_recorder_node.py` (topic list)
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/README.md` if it still lists wrong abs topics

**Behavior:**
- Keep freshness, rebase, mode gating on `/skye/policy_action`.
- When AUTONOMOUS accepts a chunk: publish the (possibly rebased) `PolicyActionChunk` to `/follower/policy_action_chunk` with stamp suitable for bridge t0 conversion; **do not** require 30 Hz JointState abs stream for motion.
- Stop primary publish to `/leader/*/command_abs` (or gate behind `policy_abs_legacy_jointstate` default **false**).
- Gripper timer may still sample chunk for gripper topics as today (out of joint interp scope) — leave gripper publishing as-is unless it hard-depends on joint ZOH player; if `ChunkPlayer` still used for gripper, keep load() but joint abs publish removed.
- On leave AUTONOMOUS: stop forwarding; existing hold/clear behavior.

- [ ] **Step 1: Implement forward publisher + disable legacy abs JointState by default**
- [ ] **Step 2: Update arbiter tests / recorder topics**
- [ ] **Step 3: Run hitl_dagger tests**

```bash
python -m pytest src/teleop_hitl/hitl_dagger/test -v
```

- [ ] **Step 4: Do not commit unless user asks**

---

### Task 4: Docs + verification checklist

**Files:**
- Modify: `docs/design/dagger_port.md` (chunk topic notes)
- Modify: `docs/design/dagger_port.md`
- Spec already has §13 hardware verification

- [ ] **Step 1: Document** `/follower/policy_action_chunk`, interpolation, Path B ZOH, `max_delta` meaning (~0.2 rad/step ≈ 11.5°/step, ~344 °/s cap), rollback flag.
- [ ] **Step 2: Add short hardware checklist pointer** (q_cmd / dq ripple / sample timing).
- [ ] **Step 3: Do not commit unless user asks**

---

### Task 5: Integration sanity (local, no Thor required if msgs available)

- [ ] **Step 1: Build packages**

```bash
source /opt/ros/humble/setup.bash
# source WBC install if needed for robot_msgs
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
colcon build --symlink-install --packages-up-to wbc_robot_bridge hitl_dagger
```

- [ ] **Step 2: Optional** publish dummy `PolicyActionChunk` and confirm bridge emits smoothly changing `/control/joint_command` at ~125 Hz (if environment allows).
- [ ] **Step 3: Report results to user; wait for Path B bench feedback before changing Path B.**

---

## Rollback

- `interpolate_action_chunk:=false` on bridge
- `policy_abs_legacy_jointstate:=true` on arbiter (if implemented) to restore old JointState abs stream for debug

## Out of scope (explicit)

- Path B interpolation (user will bench first)
- Soft blend on chunk switch
- Changing `max_delta_per_cycle` default (tunable in yaml if rejects appear)
- Gripper / WBC internal rates
