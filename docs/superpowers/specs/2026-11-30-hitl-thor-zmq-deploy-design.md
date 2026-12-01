# Design: Thor-centric HITL DAgger deploy (PC↔Thor ZMQ, 5090 remote)

Date: 2026-11-30  
Status: approved for implementation planning (2026-11-30)  
Supersedes (deploy topology only): PC-hosted arbiter/bridge + cross-host ROS DDS in [2026-11-30-hitl-policy-mpc-client-design.md](./2026-11-30-hitl-policy-mpc-client-design.md) §4–5 (MPC client / TRAJECTORY semantics **unchanged**).

---

## 1. Problem

Current Hint DAgger field bring-up spans three hosts with **cross-machine ROS DDS** (Humble PC ↔ Jazzy Thor):

```text
5090: policy :5557
Thor:  pnc (/control) + cameras + policy_mpc_client
PC:    factr_leader + wbc_robot_bridge + control_arbiter (+ keyboard)
```

Pain observed in practice:

1. PC cannot reliably discover `/control/switch_control_mode` → arbiter never applies `TRAJECTORY` → robot idle while `/skye/control_mode` still shows `AUTONOMOUS`.
2. Many terminals, domain ID mismatch, `sequence size exceeds remaining buffer`, hard to debug.
3. Operators want the **full** HITL state machine (AUTONOMOUS ↔ takeover ↔ HUMAN ↔ return), not AUTONOMOUS-only.

Leader USB stays on the PC (physically inconvenient on Thor). Policy GPU stays on 5090.

---

## 2. Goals

1. **Control plane on Thor**: `pnc`, `policy_mpc_client`, `control_arbiter`, `wbc_robot_bridge`, HITL keyboard live on Thor (one primary launch).
2. **PC is leader-only**: FACTR drivers + thin ZMQ client; **no** arbiter, **no** bridge, **no** dependency on cross-host DDS for teleop/HITL.
3. **5090 unchanged**: ZMQ DEALER/RTC to `:5557` from Thor `policy_mpc_client`.
4. **Full HITL**: AUTONOMOUS (MPC trajectory) + HUMAN teleop + handover sync + return; keyboard via SSH on Thor.
5. **Cameras out of launch**: operator starts cameras manually; launch does a **non-blocking presence check** and **warns** if expected image topics are missing.
6. Field start reduces to ~3 commands (5090 / Thor / PC).

---

## 3. Non-goals (this design)

- Moving the policy server onto Thor.
- Plugging leader Dynamixel USB into Thor.
- Auto-starting cameras inside `hitl_thor.launch` (check + warn only).
- Replacing WBC C++ `/control` API or reintroducing `./run_wired.sh mpc` as second WBC owner.
- Changing pi05 RTC contract or `policy_mpc_client` trajectory packaging (reuse existing design).
- Keeping PC↔Thor ROS DDS as the production teleop path (debug-only if needed).

---

## 4. Decisions (locked)

| Topic | Decision |
|-------|----------|
| Deploy hosts | **5090** policy; **Thor** control plane; **PC** leaders + ZMQ |
| PC↔Thor transport | **Bidirectional ZMQ** (not ROS DDS) |
| Intervention UI | `hitl_keyboard` on **Thor** (SSH TTY) |
| Cameras | Manual start; **topic presence check** → terminal WARN if missing |
| AUTONOMOUS path | Unchanged: `policy_mpc_client` → `/control/trajectory`; arbiter → `TRAJECTORY` |
| HUMAN path | Unchanged after ingress: `/skye/teleop_*` → arbiter → `/leader/*/command` → bridge → `/control/joint_command` + `JOINT_DIRECT` |
| Bridge / arbiter host | **Thor** (same DDS domain as `/control`) |
| Clock skew | Optional sync at PC gateway start (reuse / adapt `sync_remote_clock` toward Thor) |

---

## 5. Target topology

```text
5090
  serve_policy  ──ZMQ :5557──►  Thor policy_mpc_client

Thor (local ROS graph)
  pnc_gento_thor          /control active
  cameras (manual)        image topics (checked, not launched)
  policy_mpc_client       obs ↔ 5557; /control/trajectory iff AUTONOMOUS
  control_arbiter         owns switch_control_mode; /skye/control_mode
  wbc_robot_bridge        HUMAN joint_command path; auto_switch=false under HITL
  teleop_zmq_gateway      bind tcp://0.0.0.0:5600 (default)
  hitl_keyboard           SSH stdin

PC
  factr_leader left/right
  teleop_zmq_gateway      connect tcp://<thor>:5600
```

Cross-host ROS DDS is **not** required for the happy path.

---

## 6. ZMQ gateway protocol

### 6.1 Roles

| Side | Role |
|------|------|
| Thor | ZMQ **server** (bind); ROS ingress/egress to local topics |
| PC | ZMQ **client** (connect); ROS↔FACTR on localhost only |

Prefer one ROUTER/DEALER or paired PUB/SUB channels with a small framing header; exact socket type is an implementation detail as long as duplex + reconnect are covered.

### 6.2 PC → Thor (commands)

Minimum payload (per arm update, ~200–500 Hz):

- `side`: `left` \| `right`
- `t_ns`: publisher stamp
- `q[7]`: leader joint command (same semantics as `/skye/teleop_action_{side}`)
- `gripper`: scalar (same as `/skye/teleop_gripper_{side}`)

Thor maps to:

- `/skye/teleop_action_{side}`
- `/skye/teleop_gripper_{side}`

Arbiter / remaps **unchanged**.

### 6.3 Thor → PC (state) — required for HUMAN

Minimum payload (~200 Hz):

- `side`
- `t_ns`
- follower `joint_states` (positions used by leader grav-comp / sync)
- optional: compact HITL hints (`control_mode`, sync flags) if leader needs them without a second channel

PC maps to the topics `factr_leader` already expects (today: `/follower/{side}/joint_states` via remap).

### 6.4 Liveness / safety

- Heartbeat / frame age watchdog on both ends.
- Link loss: Thor stops accepting stale teleop as live HUMAN commands (arbiter/bridge existing timeouts apply); PC leaders drop torque-assist or freeze per existing leader safety if follower state expires.
- No silent dual-writers: only Thor bridge publishes `/control/joint_command`.

### 6.5 Default endpoint

- `tcp://0.0.0.0:5600` bind on Thor; PC `thor_zmq:=tcp://<thor-ip>:5600`.
- Overridable via launch params / env (`TELEOP_ZMQ_ENDPOINT`).

### 6.6 Mode / status bridge (`MSG_TOPIC`)

Beyond §6.2–6.3 CMD/STATE/HB, `teleop_zmq_gateway` uses framed **`MSG_TOPIC`** (same `TZG1` / version 1) for sparse control-plane strings:

| Direction | ROS topics | Role |
|-----------|------------|------|
| Thor → PC | `/mode/switch_sync`, `switch_teleop`, `switch_stop` | Arbiter drives PC `factr_leader` mode FSM after Thor keyboard `q` / `e` / `w` — **no** manual PC publish of `/mode/switch_sync` in production. |
| PC → Thor | `/teleop/state` | Leader aggregate state for arbiter `SYNCED` / handover completion. |
| PC → Thor | `/leader_arm/{left,right}/sync_progress` | Per-arm sync progress during `HANDOVER_SYNC`. |

QoS matches existing consumers (mode events RELIABLE; latched `/teleop/state` RELIABLE + TRANSIENT_LOCAL on both ends). STATE freshness uses send-side wall clock on the wire and local publish stamps on PC so leaders do not reject follower states due to cross-host stamp skew. One Thor ROUTER serves one PC DEALER identity at a time.

Field acceptance: Thor `q` → `HANDOVER_SYNC`; within seconds PC leaders leave IDLE and reach `SYNCED` over ZMQ alone, then `e` → HUMAN. See `docs/Dagger/new_启动文档.md` §5 and plan `docs/superpowers/plans/2026-12-01-zmq-mode-bridge-qos.md`.

---

## 7. Launch surface

### 7.1 Thor — `hitl_thor.launch.py`

Starts (or documents external):

- Assumes `pnc` already brought up **or** optional include (param); default: **expect external** `pnc_gento_thor bringup` (same as today) to avoid double-UDP.
- `policy_mpc_client` (`inference_endpoint`)
- `control_arbiter` (`robot_profile:=thor`, `policy_exec_mode:=mpc_trajectory`)
- `wbc_robot_bridge` (`auto_switch_control_mode:=false`)
- `teleop_zmq_gateway` (server)
- `hitl_keyboard` (needs TTY; warn if not)
- **Camera check node/timer**: look for configured image topics (defaults match wired):
  - `/head_d435/camera/color/image_raw`
  - `/left_wrist_d405/camera/color/image_raw`
  - `/right_wrist_d405/camera/color/image_raw`  
  If any missing after grace period → `WARN` on console (repeat throttled). **Do not** fail launch; **do not** start cameras.

Example:

```bash
ros2 launch hitl_dagger hitl_thor.launch.py \
  inference_endpoint:=tcp://192.168.201.253:5557 \
  zmq_bind:=tcp://0.0.0.0:5600 \
  robot_profile:=thor
```

### 7.2 PC — `factr_leader_zmq.launch.py`

- `factr_leader` left/right (device yaml as today)
- `teleop_zmq_gateway` (client)
- Remap leader outputs into gateway; inject follower states from gateway
- **No** `hitl_enable` bridge/arbiter on PC

Example:

```bash
ros2 launch teleop_bringup factr_leader_zmq.launch.py \
  leader_device:=device_a \
  side:=dual \
  thor_zmq:=tcp://6.6.7.101:5600
```

### 7.3 5090

Unchanged `serve_policy` / `:5557`.

---

## 8. Control flows (unchanged semantics)

```text
AUTONOMOUS:
  arbiter → switch TRAJECTORY
  policy_mpc_client gated by /skye/control_mode → /control/trajectory

takeover (q on Thor):
  stop trajectory publish; HANDOVER_SYNC using follower states
  (states reach PC leaders via ZMQ for sync motion)

enter_teleop (e):
  HUMAN; switch JOINT_DIRECT
  PC leader cmds → ZMQ → /skye/teleop_* → arbiter → bridge → /control/joint_command

return (w):
  back to AUTONOMOUS; trajectory resumes without restarting client
```

---

## 9. Implementation plan (high level)

1. **`teleop_zmq_gateway` package/node**: framing, duplex, ROS↔ZMQ maps, watchdog, params.
2. **Thor `hitl_thor.launch.py`**: compose arbiter + bridge + gateway(server) + policy client + keyboard + camera checker.
3. **PC `factr_leader_zmq.launch.py`**: leaders + gateway(client); drop DDS teleop path from default HITL docs.
4. **Integration**: full HITL acceptance on hardware; update `docs/Dagger/new_启动文档.md` + `运控wbc_hitl.md`.
5. **Deprecate** (doc-only first): PC `factr_wbc.launch.py` + `hitl_dagger.launch.py` as the primary HITL path (keep as fallback until gateway proven).

---

## 10. Acceptance

1. With cameras started manually: AUTONOMOUS motion; `/control/trajectory` ~30 Hz; arbiter log shows `WBC control_mode=TRAJECTORY`.
2. Without cameras: launch still up; **WARN** lists missing image topics; policy client may degrade (existing behavior) but stack does not hard-crash on check alone.
3. SSH on Thor: `q` → SYNCED → `e` → HUMAN; moving leader moves follower.
4. `w` → AUTONOMOUS; trajectory returns without process restart.
5. Disconnect PC ZMQ: Thor does not keep applying stale HUMAN cmds; safe hold/timeout.
6. PC `ros2 topic list` need not show `/control/*` for success.

---

## 11. Risks

| Risk | Mitigation |
|------|------------|
| ZMQ latency / jitter on HUMAN | Timestamp + age drop; match prior DDS rate; measure RTT |
| Humble vs Jazzy only on local Thor graph | Entire `/control` graph same distro on Thor |
| Camera check false negatives (late start) | Throttled re-check; WARN not FATAL |
| Keyboard without TTY over plain SSH | Document `ssh -t`; line-mode fallback already in keyboard node |
| Dual bring-up of old PC HITL + new Thor stack | Docs: mutually exclusive; different default ports/params |

---

## 12. Open points (non-blocking)

- Exact ZMQ pattern (ROUTER/DEALER vs dual PUB/SUB) — choose at implementation for reconnect ergonomics.
- Whether `pnc` is `IncludeLaunch` vs external-only — default external.
- Compress state channel if Wi-Fi; default assume wired `6.6.7.0/24`.
