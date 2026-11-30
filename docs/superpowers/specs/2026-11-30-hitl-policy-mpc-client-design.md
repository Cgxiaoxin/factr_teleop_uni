# Design: HITL Policy MPC Client (RTC + `/control/trajectory`)

Date: 2026-11-30  
Status: approved for implementation planning (2026-11-30)  
Scope: Align Hint DAgger AUTONOMOUS execution with the validated wired MPC path; keep HUMAN on existing bridge `JOINT_DIRECT` teleop.

Reference runtime (Thor backup, inspected): `runtime-left-wired.tar.gz` → `remote_inference_async/` (`async_robot_client.py`, `wbc_backend.py`, `run_wired.sh`).

---

## 1. Problem

Current Hint DAgger AUTONOMOUS path:

```text
Policy → /skye/policy_action → arbiter → /follower/policy_action_chunk
  → wbc_robot_bridge linear interp @ 125 Hz → /control/joint_command
  → WBC JOINT_DIRECT (lowpass + OTG)
```

Validated wired path (`./run_wired.sh mpc`):

```text
Cameras + /joint_states → async_robot_client
  ↔ ZMQ DEALER :5557 (observation / policy_chunk)
  → ActionBuffer RTC merge + safety + 30 Hz pop
  → wbc_backend.publish_action → /control/trajectory (source=INFERENCE)
  → native WBC TRAJECTORY + method=mpc
```

Why AUTONOMOUS feels worse today:

1. **Wrong control modality**: single-pose `JOINT_DIRECT` vs timed `Trajectory` + MPC horizon tracking.
2. **No RTC merge / 30 Hz execution queue**: hard-replace interpolated chunks; latency causes pause / seam jumps.
3. **Arbiter gate bug**: `ChunkPlayer` requires `chunk_size == 16`; real policies (e.g. horizon 50) are rejected before forward.
4. **No observation↔5557 closed loop** in the HITL stack (wired client owns this).

---

## 2. Goals

1. AUTONOMOUS motion quality matches wired MPC: RTC merge, 30 Hz setpoints packaged as `robot_msgs/Trajectory` (`source=INFERENCE`) on `/control/trajectory`.
2. Hint DAgger `control_arbiter` only arbitrates HUMAN ↔ AUTONOMOUS (and handover); it does **not** execute policy joints via bridge chunk interpolation.
3. HUMAN teleop stays on `wbc_robot_bridge` → `/control/joint_command` → `JOINT_DIRECT`.
4. Closed-loop observation to the policy server (joint state + cameras) lives in the Thor-side client, same role as wired `async_robot_client`.
5. Never start a second native WBC owner while `pnc_gento_thor` already owns UDP `3720–3724`.

---

## 3. Non-goals (v1)

- Replacing `pnc_gento_thor` with wired `run_wbc_control.sh`.
- Running the full `./run_wired.sh mpc` alongside HITL (it launches its own WBC and refuses occupied controller ports).
- Porting left-gripper SDK / Gento direct paths; keep `LEFT_GRIPPER_ENABLED=0` semantics from wired unless separately scoped.
- Changing FACTR leader dynamics or HUMAN topic remaps (`hitl_enable`).
- Training-time RTC model changes; use existing pi05 RTC server contract (`RTC_MAX_PREFIX=10`, `RTC_ACTION_HORIZON=50`).
- Rewriting the 2.5k-line client from scratch when porting wired logic is available.

---

## 4. Decisions (locked)

| Topic | Decision |
|-------|----------|
| Client placement | New independent package/node: **`policy_mpc_client`** (not inside arbiter, not extending bridge as primary path) |
| Policy transport | **ZMQ DEALER** to `tcp://192.168.201.253:5557` (override via env/params) |
| Observation loop | **Yes** — client packs cameras + joint/gripper state → 5557 (wired parity) |
| Execution topic | `/control/trajectory`, `source=INFERENCE`, joint `time_from_start` per `robot_msgs` inference-joint |
| Control mode owner | **`control_arbiter`** calls `/control/switch_control_mode` |
| AUTONOMOUS mode | `TRAJECTORY` (+ servoing as today on Thor, typically impedance) |
| HUMAN / handover mode | `JOINT_DIRECT` so bridge teleop works |
| Client gating | Subscribe `/skye/control_mode`; publish trajectory **only** in `AUTONOMOUS`; on leave: stop publish, clear RTC queue, optional `/control/hold` |
| Deploy host | **Thor** (same machine as WBC + cameras) |
| PC role | FACTR leaders + `hitl_dagger` arbiter (+ optional recorder/keyboard) |
| Source of truth for RTC/exec | Port from `remote_inference_async` (`ActionBuffer`, dealer, `WbcRobot.publish_action`) |
| Legacy Path A | Disable AUTONOMOUS forward to `/follower/policy_action_chunk` by default (param rollback allowed) |

---

## 5. Target topology

```text
[5090] serve_policy / pi05_rtc :5557
              ↑ obs / ↓ chunk
[Thor] policy_mpc_client
         cameras + /joint_states|/joint_command
         RTC ActionBuffer + 30 Hz
         → /control/trajectory          (only if mode=AUTONOMOUS)
[Thor] pnc_gento_thor /control          (single UDP owner)
         TRAJECTORY+MPC  ←── AUTONOMOUS
         JOINT_DIRECT    ←── HUMAN (from bridge)

[PC] FACTR (hitl_enable:=true) → /skye/teleop_*
[PC] control_arbiter
       HUMAN:    /leader/*/command → wbc_robot_bridge → /control/joint_command
       modes:    /skye/control_mode
       switch:   /control/switch_control_mode  (TRAJECTORY ↔ JOINT_DIRECT)
       return/takeover/stop as today
```

Hard mutual exclusion:

- At most one stream drives arms: either Trajectory (policy) or JointCommand (teleop).
- Client must not publish Trajectory while mode ≠ AUTONOMOUS.
- Bridge must not fight an active Trajectory session; arbiter switches to `JOINT_DIRECT` before enabling HUMAN relative forward (existing hold_current handshake retained).

---

## 6. Component design

### 6.1 `policy_mpc_client` (Thor)

Responsibilities:

1. Start/reuse camera subscriptions (wired `ensure_cameras` / ROS image topics).
2. Read WBC feedback (`/joint_states`, `/joint_command`, diagnostics/fault as wired).
3. ZMQ DEALER: send `observation` (incl. RTC prefix fields when enabled); receive `action` chunks.
4. `ActionBuffer.merge` / `pop_next` at `ACTION_HZ=30` with wired RTC params (`RTC_MAX_PREFIX=10`, `RTC_ACTION_HORIZON=50`, history horizon 8).
5. Safety checks already present in wired client (arm jump / rate limits) — preserve behavior.
6. `WbcRobot`-equivalent: build `Trajectory` with current action + future queue offsets; publish `/control/trajectory`.
7. Gate on `/skye/control_mode` (RELIABLE + TRANSIENT_LOCAL as published by arbiter).
8. Do **not** call `switch_control_mode` in steady state (arbiter owns it). May call `/control/hold` when leaving AUTONOMOUS if arbiter has not already frozen.

Non-responsibilities:

- Starting native `run_wbc_control.sh`.
- HUMAN teleop mapping.
- Writing `/skye/policy_action` or `/follower/policy_action_chunk`.

Package layout (implementation plan may refine paths):

```text
ros2_ws/src/teleop_hitl/policy_mpc_client/
  policy_mpc_client/          # ported modules (buffer, dealer, backend adapter)
  scripts/policy_mpc_client
  launch/policy_mpc_client.launch.py
  config/default.yaml
```

Keep a thin shim so Thor can also run via shell similar to `run_robot.sh` **without** spawning WBC.

### 6.2 `control_arbiter` changes (PC)

Add:

1. Client for `/control/switch_control_mode`.
2. On transition to **AUTONOMOUS** (`return` / initial / stop-to-auto): request `TRAJECTORY` (servoing_mode configurable, default `impedance`, `rt_group=AB`).
3. On **takeover** / enter HUMAN path: after hold as today, request `JOINT_DIRECT` before relative teleop is meaningful.
4. Stop publishing policy chunks to `/follower/policy_action_chunk` when `policy_exec_mode:=mpc_trajectory` (new param, default true once landed).
5. Retain mode topic `/skye/control_mode` as the client’s source of truth.

Remove / disable by default:

- AUTONOMOUS dependence on `ChunkPlayer` for joint execution (gripper-only sampling optional; do not gate Trajectory path on `chunk_size==16`).

### 6.3 `wbc_robot_bridge`

No change required for AUTONOMOUS MPC path. Continues HUMAN `JOINT_DIRECT` streaming.  
Optional: document that `/follower/policy_action_chunk` is legacy/debug when `policy_exec_mode:=mpc_trajectory`.

### 6.4 Mode switch timing

| Event | Arbiter | Client | Bridge |
|-------|---------|--------|--------|
| Boot AUTONOMOUS | switch → TRAJECTORY; publish mode | start obs loop; publish Trajectory when armed | idle (no teleop cmds) |
| takeover | hold_current; switch → JOINT_DIRECT; HANDOVER_SYNC | stop Trajectory; clear buffer; **pause policy requests** and do not apply chunks | quiet until HUMAN |
| enter_teleop → HUMAN | switch_teleop leaders | stay gated off | relative commands |
| return → AUTONOMOUS | switch → TRAJECTORY; freshness window | clear stale chunks; resume apply when mode AUTONOMOUS | no abs chunk path |

**Obs during HUMAN (v1 decision):** keep ZMQ connection alive; **do not apply** action chunks; optionally still refresh observations at low rate or pause requests — prefer **pause policy requests** while not AUTONOMOUS to avoid wasting GPU and stale merges (explicit in implementation plan tests).

---

## 7. Trajectory message contract

Match wired `WbcRobot._trajectory` / `robot_msgs` § inference-joint:

| Field | Value |
|-------|--------|
| `header.stamp` | Observation-aligned when available; else publish time |
| `source` | `INFERENCE` |
| `joint_names` | `Joint1_L`…`Joint7_L`, `Joint1_R`…`Joint7_R`, optional `gripper_R` |
| `points[0]` | Current setpoint, `time_from_start = 0` |
| `points[1…]` | Future buffer actions with `time_from_start = k / ACTION_HZ` |
| Units | Wired converts policy deg → rad in message; preserve that convention in the port |

QoS: RELIABLE, VOLATILE, KEEP_LAST(1) per WBC docs.

---

## 8. Startup procedure (target)

### 5090

1. Start pi05 RTC policy server on `:5557`.

### Thor

1. `pnc_gento_thor bringup` — `/control` active (existing HITL prerequisite).
2. Cameras — same topics as wired (`head_d435`, `left_wrist_d405`, `right_wrist_d405`) unless overridden.
3. `policy_mpc_client` — connects to `INFERENCE_ENDPOINT`, gates on `/skye/control_mode`.

**Do not** run `./run_wired.sh mpc` (starts second WBC).

### PC

1. Source Humble + `wbc_python`/`robot_msgs` + `factr_teleop_uni` install (no conda for ROS nodes).
2. `ros2 launch teleop_bringup factr_wbc.launch.py … hitl_enable:=true`
3. `ros2 launch hitl_dagger hitl_dagger.launch.py robot_profile:=thor …`

Dummy `/skye/policy_action` is **not** used for the MPC path.

---

## 9. Compatibility / rollback

| Flag / mode | Behavior |
|-------------|----------|
| `policy_exec_mode:=mpc_trajectory` (default after land) | This design |
| `policy_exec_mode:=bridge_chunk` | Restore arbiter → `/follower/policy_action_chunk` Path A (debug only) |
| Client down, mode AUTONOMOUS | Arms hold last Trajectory / hold service; operator takeover still works |

---

## 10. Testing

1. **Unit**: `ActionBuffer.merge` / RTC prefix snapshot (port existing tests if present; add minimal if not).
2. **Unit**: Trajectory builder 16D → `Trajectory` shape / `time_from_start` monotonic.
3. **Unit**: Mode gate — non-AUTONOMOUS suppresses publish.
4. **Arbiter**: mode transition invokes switch_control_mode with expected enums (mock client).
5. **Integration (Thor)**: AUTONOMOUS tracks policy; `takeover` → HUMAN teleop; `return` → Trajectory resumes without UDP owner conflict.
6. **Negative**: starting client while documenting that `run_wired.sh` must not co-own controller.

---

## 11. Documentation updates

- `docs/Dagger/运控wbc_hitl.md` — Thor client steps; remove reliance on `pub_dummy_policy_chunk` for real AUTONOMOUS MPC.
- `docs/design/dagger_port.md` — mark UniJEPA/ROS chunk path superseded by ZMQ MPC client for execution.
- Field checklist: [../../Dagger/运控wbc_hitl.md](../../Dagger/运控wbc_hitl.md) · Implementation plan: [../plans/2026-11-30-hitl-policy-mpc-client.md](../plans/2026-11-30-hitl-policy-mpc-client.md)
- Note relation to older `2026-11-20-action-chunk-interpolation-design.md`: Path A remains optional rollback, not the primary AUTONOMOUS path.

---

## 12. Open implementation details (resolved in plan, not blocking design)

- Exact ROS 2 distro on Thor client env (wired uses Jazzy venv; HITL PC uses Humble) — client runs on Thor with Thor’s ROS + `robot_msgs`.
- Whether `policy_mpc_client` is ament Python package only vs also shell wrappers under `scripts/`.
- Servoing_mode string and `rt_group` defaults copied from successful wired `prepare_policy` / Thor bringup practice.

---

## 13. Success criteria

1. AUTONOMOUS uses `/control/trajectory` + `TRAJECTORY` mode; no dependence on `/follower/policy_action_chunk` for motion.
2. HUMAN teleop unchanged in feel after mode switch to `JOINT_DIRECT`.
3. Seamless `takeover` / `return` without dual WBC owners or dual writers.
4. Motion quality subjectively/objectively closer to `run_wired.sh mpc` than to bridge-interpolated JOINT_DIRECT.
