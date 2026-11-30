# HITL Policy MPC Client Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** AUTONOMOUS runs Thor-side ZMQ RTC client → `/control/trajectory` + WBC `TRAJECTORY`/MPC; Hint DAgger arbiter only arbitrates and switches `TRAJECTORY` ↔ `JOINT_DIRECT`; HUMAN stays on bridge teleop.

**Architecture:** Port wired `ActionBuffer` / trajectory publish / dealer loop into new `policy_mpc_client` (no second WBC owner). Gate apply+obs-requests on `/skye/control_mode==AUTONOMOUS`. Arbiter gains `switch_control_mode` + `policy_exec_mode`. Bridge stops auto-claiming `JOINT_DIRECT` when HITL owns modes.

**Tech Stack:** ROS 2 (Thor: Jazzy/`robot_msgs` as on device; PC: Humble), Python 3, numpy, pyzmq, pytest, existing `hitl_dagger` / `wbc_robot_bridge`.

**Spec:** `docs/superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md`  
**Field checklist:** `docs/Dagger/运控wbc_hitl.md` · **Port status:** `docs/design/dagger_port.md`

**Reference sources (do not vendor the whole tarball):**  
`_wired_extract/runtime-left-wired/remote_inference_async/{async_robot_client.py,wbc_backend.py,protocol.py,run_robot.sh}`

## Global Constraints

- Do **not** start `run_wbc_control.sh` / full `run_wired.sh mpc` beside `pnc_gento_thor`.
- Client must **not** call `/control/switch_control_mode` in steady state (arbiter owns it).
- Pause **policy requests and action apply** when mode ≠ `AUTONOMOUS`; keep ZMQ socket alive.
- Default `policy_exec_mode:=mpc_trajectory` (no `/follower/policy_action_chunk` for motion).
- Rollback: `policy_exec_mode:=bridge_chunk` restores Path A.
- Preserve wired RTC defaults: `RTC_MAX_PREFIX=10`, `RTC_ACTION_HORIZON=50`, `ACTION_HZ=30`, `ACTION_DIM=16`.
- Do not commit unless the user asks.
- Do not commit `runtime-left-wired.tar.gz` / `_wired_extract/`.

---

## File map

| File | Role |
|------|------|
| `ros2_ws/src/teleop_hitl/policy_mpc_client/` | New ament Python package (Thor client) |
| `…/policy_mpc_client/action_buffer.py` | Ported `ActionBuffer` (pure) |
| `…/policy_mpc_client/trajectory_builder.py` | 16D + futures → `Trajectory` fields (pure; no rclpy in unit tests) |
| `…/policy_mpc_client/mode_gate.py` | AUTONOMOUS apply/request gating (pure) |
| `…/policy_mpc_client/wbc_adapter.py` | Port of `WbcRobot` without mode ownership |
| `…/policy_mpc_client/client_main.py` | Port/adapt `async_robot_client.main` + mode gate |
| `…/policy_mpc_client/protocol.py` | Port wired protocol-v5 helpers as needed |
| `…/launch/policy_mpc_client.launch.py` | Thor launch (no WBC spawn) |
| `…/config/default.yaml` | Endpoint, RTC, camera topics |
| `…/scripts/run_policy_mpc_client.sh` | Shell entry like `run_robot.sh` minus WBC |
| `hitl_dagger/.../control_arbiter_node.py` | `switch_control_mode` + `policy_exec_mode` |
| `hitl_dagger/config/profiles/thor.yaml` | New params |
| `wbc_robot_bridge/bridge_node.py` | `auto_switch_control_mode` flag |
| `teleop_bringup/.../factr_wbc.launch.py` | Pass bridge flag when `hitl_enable` |
| `docs/Dagger/运控wbc_hitl.md` | Startup: Thor client steps |
| `docs/design/dagger_port.md` | Mark Path A secondary |

---

### Task 1: Pure `ActionBuffer` + unit tests (TDD)

**Files:**
- Create: `ros2_ws/src/teleop_hitl/policy_mpc_client/policy_mpc_client/__init__.py`
- Create: `ros2_ws/src/teleop_hitl/policy_mpc_client/policy_mpc_client/action_buffer.py`
- Create: `ros2_ws/src/teleop_hitl/policy_mpc_client/test/test_action_buffer.py`
- Create minimal package scaffolding: `package.xml`, `setup.py` or `CMakeLists.txt`+`setup.cfg`, `resource/policy_mpc_client` (ament_python preferred; mirror `wbc_robot_bridge` if that is setuptools)

**Interfaces:**
- Consumes: `ACTION_DIM = 16` constant in `action_buffer.py` (or shared `constants.py`)
- Produces:
  - `class ActionBuffer` with `merge(actions, start_timestep, action_stride=1) -> tuple[int,int]`, `pop_next() -> tuple[int, np.ndarray] | None`, `snapshot_rtc_prefix(*, action_horizon, max_prefix) -> tuple[np.ndarray, np.ndarray]`, `snapshot_future_actions(horizon=50) -> list[tuple[int, np.ndarray]]`, `reset_phase(*, last_completed_timestep: int) -> int`, `clear_pending() -> int`
- Behavior: copy from `_wired_extract/.../async_robot_client.py` `ActionBuffer` (lines ~139–268)

- [ ] **Step 1: Scaffold empty package** so pytest can import `policy_mpc_client`

```bash
mkdir -p ros2_ws/src/teleop_hitl/policy_mpc_client/policy_mpc_client
mkdir -p ros2_ws/src/teleop_hitl/policy_mpc_client/test
# package.xml: ament_python, depend rclpy (later), exec_depend python3-numpy, python3-zmq
# setup.py packages=['policy_mpc_client'], tests via pytest
touch ros2_ws/src/teleop_hitl/policy_mpc_client/policy_mpc_client/__init__.py
```

- [ ] **Step 2: Write failing tests**

```python
import numpy as np
from policy_mpc_client.action_buffer import ACTION_DIM, ActionBuffer


def test_merge_and_pop_in_order():
    buf = ActionBuffer(aggregate="latest")
    chunk = np.arange(3 * ACTION_DIM, dtype=np.float32).reshape(3, ACTION_DIM)
    accepted, stale = buf.merge(chunk, start_timestep=0)
    assert accepted == 3 and stale == 0
    t0, a0 = buf.pop_next()
    assert t0 == 0 and a0.shape == (ACTION_DIM,)


def test_stale_timesteps_ignored():
    buf = ActionBuffer(aggregate="latest")
    buf.merge(np.zeros((2, ACTION_DIM), np.float32), 0)
    buf.pop_next()
    accepted, stale = buf.merge(np.ones((2, ACTION_DIM), np.float32), 0)
    assert stale >= 1


def test_rtc_prefix_contiguous():
    buf = ActionBuffer(aggregate="latest")
    buf.merge(np.zeros((5, ACTION_DIM), np.float32), 0)
    buf.pop_next()
    prefix, pad = buf.snapshot_rtc_prefix(action_horizon=50, max_prefix=10)
    assert prefix.shape == (50, ACTION_DIM)
    assert pad.dtype == np.bool_
    assert pad[0] == False
```

- [ ] **Step 3: Run tests — expect FAIL** (module missing)

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
PYTHONPATH=src/teleop_hitl/policy_mpc_client:$PYTHONPATH \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/teleop_hitl/policy_mpc_client/test/test_action_buffer.py -v
```

- [ ] **Step 4: Implement `action_buffer.py`** by porting wired `ActionBuffer` + `ACTION_DIM=16`

- [ ] **Step 5: Run tests — expect PASS**

- [ ] **Step 6: Do not commit unless user asks**

---

### Task 2: Pure trajectory builder + mode gate (TDD)

**Files:**
- Create: `…/policy_mpc_client/trajectory_builder.py`
- Create: `…/policy_mpc_client/mode_gate.py`
- Create: `…/test/test_trajectory_builder.py`
- Create: `…/test/test_mode_gate.py`

**Interfaces:**
- Produces:
  - `ARM_NAMES: list[str]` — `Joint{i}_{L|R}` for i in 1..7
  - `build_inference_joint_trajectory(*, action: np.ndarray, future: list[tuple[int, np.ndarray]], action_hz: float, include_gripper: bool) -> dict` with keys `source="INFERENCE"`, `joint_names`, `points: list[{positions_rad: list[float], time_from_start_s: float}]`
  - Policy vector is **degrees** for joints (wired); convert with `np.deg2rad` on first 14; gripper via same mapping as `wbc_backend.policy_gripper_to_opening` (copy helper into this module or `gripper_units.py`)
  - `class ModeGate`: `on_mode(mode: str) -> None`; `requests_allowed() -> bool`; `apply_allowed() -> bool`; both True iff mode == `"AUTONOMOUS"`; leaving AUTONOMOUS exposes `should_clear_buffer() -> bool` once per transition

- [ ] **Step 1: Failing tests**

```python
import numpy as np
from policy_mpc_client.trajectory_builder import build_inference_joint_trajectory, ARM_NAMES
from policy_mpc_client.mode_gate import ModeGate


def test_trajectory_time_offsets():
    action = np.zeros(16, np.float32)
    future = [(1, np.ones(16, np.float32)), (2, np.full(16, 2.0, np.float32))]
    msg = build_inference_joint_trajectory(
        action=action, future=future, action_hz=30.0, include_gripper=True)
    assert msg["source"] == "INFERENCE"
    assert len(msg["joint_names"]) == 15  # 14 joints + gripper_R
    assert msg["points"][0]["time_from_start_s"] == 0.0
    assert abs(msg["points"][1]["time_from_start_s"] - 1/30) < 1e-9


def test_mode_gate_pauses_outside_autonomous():
    g = ModeGate()
    g.on_mode("AUTONOMOUS")
    assert g.requests_allowed() and g.apply_allowed()
    g.on_mode("HUMAN")
    assert not g.requests_allowed() and not g.apply_allowed()
    assert g.should_clear_buffer() is True
    assert g.should_clear_buffer() is False  # edge only once
```

- [ ] **Step 2: Implement builders/gate; tests PASS**

- [ ] **Step 3: Do not commit unless user asks**

---

### Task 3: `WbcAdapter` (ROS) without mode ownership

**Files:**
- Create: `…/policy_mpc_client/wbc_adapter.py`
- Create: `…/test/test_wbc_adapter_trajectory.py` (pure builder integration; ROS smoke optional)
- Modify/port helpers from `_wired_extract/.../wbc_backend.py`

**Interfaces:**
- Produces: `class WbcAdapter` with:
  - `publish_action(action, enabled_arms={0,1})` → publish `/control/trajectory` using `build_inference_joint_trajectory` + `set_future_actions` / `snapshot_future_actions` pattern from wired
  - `get_rt_dict()` / joint samples from `/joint_states` + `/joint_command` (same as wired)
  - **Removed / no-op:** `_switch` / `prepare_policy` mode switching — document that arbiter must already be in `TRAJECTORY`
  - Optional: `hold()` calling `/control/hold` when mode gate clears

- [ ] **Step 1:** Port `WbcRobot` → `WbcAdapter`; delete or stub `prepare_policy` initial PTP if it requires mode switch — for v1, **skip auto initial move**; rely on operator/bringup pose (note in launch README). If wired initial move is required for your cell, gate it behind `enable_prepare_ptp:=false` default.

- [ ] **Step 2:** Unit-test that `publish_action` path builds finite positions length matching `joint_names` (can test via extracting `_trajectory` logic without spinning ROS by calling `build_inference_joint_trajectory`).

- [ ] **Step 3: Do not commit unless user asks**

---

### Task 4: Client main loop + mode subscription

**Files:**
- Create: `…/policy_mpc_client/client_main.py` (adapt `async_robot_client.py`)
- Create: `…/policy_mpc_client/protocol.py` (port needed symbols from wired `protocol.py`)
- Create: `…/scripts/policy_mpc_client` entrypoint
- Create: `…/scripts/run_policy_mpc_client.sh`
- Create: `…/launch/policy_mpc_client.launch.py`
- Create: `…/config/default.yaml`

**Interfaces:**
- Consumes: `ModeGate`, `ActionBuffer`, `WbcAdapter`, ZMQ dealer
- Subscribes: `/skye/control_mode` (`hitl_dagger/msg/ControlMode` or `std_msgs/String` fallback — **prefer `ControlMode.mode` field**, QoS RELIABLE + TRANSIENT_LOCAL depth 1)
- Env/params: `INFERENCE_ENDPOINT` default `tcp://192.168.201.253:5557`, RTC 10/50, cameras as wired `run_robot.sh`

**Behavior patches vs wired `async_robot_client`:**
1. Before sending observation: `if not gate.requests_allowed(): skip request`.
2. Before `publish_action` / merge apply: `if not gate.apply_allowed(): drop chunk / skip pop`.
3. On `should_clear_buffer()`: `actions.reset_phase(...)` or `clear_pending()`; optional `hold()`.
4. Do not invoke WBC mode switch.
5. Do not spawn native control.

- [ ] **Step 1: Copy** wired `async_robot_client.py` into `client_main.py` and trim imports to package-local modules; keep RTC/observation loop intact.

- [ ] **Step 2: Insert ModeGate hooks** at request + apply sites (search for `publish_action`, observation send, `actions.merge`).

- [ ] **Step 3: Shell script** `run_policy_mpc_client.sh`:
  - Source Thor ROS + camera ws (params)
  - `ensure_cameras` optional (call existing script path via param, or document external camera launch)
  - Exec `python -m policy_mpc_client.client_main ...` with wired-equivalent CLI flags
  - **Never** call `run_wbc_control.sh`

- [ ] **Step 4: Launch file** exposes endpoint, RTC, `skip_cameras`.

- [ ] **Step 5: Smoke on Thor (manual):** with `pnc_gento_thor` up and arbiter publishing `AUTONOMOUS`, confirm `/control/trajectory` hz > 0; switch mode to HUMAN (ros2 topic or intervention) → trajectory stops.

- [ ] **Step 6: Do not commit unless user asks**

---

### Task 5: Arbiter owns `switch_control_mode` + `policy_exec_mode`

**Files:**
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/control_arbiter_node.py`
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/config/profiles/thor.yaml`
- Modify: `ros2_ws/src/teleop_hitl/hitl_dagger/test/test_control_mode.py` and/or new `test_arbiter_wbc_mode.py`
- Optional: extract pure helper `wbc_mode_requests.py` for testability

**Interfaces:**
- New params:
  - `policy_exec_mode` string: `mpc_trajectory` | `bridge_chunk` (default `mpc_trajectory`)
  - `wbc_switch_enable` bool default true
  - `wbc_servoing_mode` string default `impedance`
  - `wbc_rt_group` string default `AB`
  - `wbc_switch_service` default `/control/switch_control_mode`
- Produces: on mode enter AUTONOMOUS → async `SwitchControlMode(TRAJECTORY, …)`; on enter HANDOVER_SYNC from takeover → `JOINT_DIRECT` after initiating hold (order: hold_current, then JOINT_DIRECT, then sync — match design table)
- When `policy_exec_mode==mpc_trajectory`: `_forward_policy_chunk` no-op; do not require `ChunkPlayer.load` success to “accept” anything from `/skye/policy_action` (subscription may remain unused); legacy abs JointState path stays off

- [ ] **Step 1: Pure helper tests**

```python
from robot_msgs.srv import SwitchControlMode  # only if importable in unit env; else use int constants 0/1

def desired_control_mode(state_name: str) -> int:
    # AUTONOMOUS -> TRAJECTORY (0); HANDOVER_SYNC/HUMAN/FAULT -> JOINT_DIRECT (1)
    ...
```

Implement mapping in `hitl_dagger/wbc_mode_policy.py` and unit-test without ROS spinning.

- [ ] **Step 2: Wire client** in `ControlArbiterNode.__init__`; call on `_cancel_handover` / takeover / boot (`_publish_mode` first tick).

- [ ] **Step 3: Gate `_policy_callback`**

```python
if self._policy_exec_mode == "mpc_trajectory":
    self._policy_version = msg.policy_version
    return  # execution is Thor client; ignore ROS chunks
# else existing Path A forward...
```

- [ ] **Step 4: Run hitl_dagger unit tests**

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash  # after colcon build --packages-up-to hitl_dagger
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src/teleop_hitl/hitl_dagger:$PYTHONPATH \
  /usr/bin/python3.10 -m pytest src/teleop_hitl/hitl_dagger/test -v
```

- [ ] **Step 5: Do not commit unless user asks**

---

### Task 6: Bridge must not steal mode under HITL

**Files:**
- Modify: `ros2_ws/src/followers/wbc_robot_bridge/wbc_robot_bridge/bridge_node.py`
- Modify: `ros2_ws/src/followers/wbc_robot_bridge/config/wbc_robot_bridge.yaml`
- Modify: `ros2_ws/src/teleop_bringup/launch/factr_wbc.launch.py` (or wherever bridge params set)

**Problem:** Bridge `connect_on_startup` currently forces `JOINT_DIRECT`, fighting arbiter’s `TRAJECTORY` for AUTONOMOUS.

**Change:**
- Add param `auto_switch_control_mode` default `true` (preserve pure teleop).
- When `false`: skip `_try_switch` / treat `_mode_ready=True` after cfg available (or wait for `/control` active without switching).
- `factr_wbc.launch.py` with `hitl_enable:=true` passes `auto_switch_control_mode:=false` to bridge.

- [ ] **Step 1: Implement flag + launch wiring**

- [ ] **Step 2: Document in bridge README one line**

- [ ] **Step 3: Do not commit unless user asks**

---

### Task 7: Docs + field checklist

**Files:**
- Modify: `docs/Dagger/运控wbc_hitl.md`
- Modify: `docs/design/dagger_port.md`
- Optional: `ros2_ws/src/teleop_hitl/policy_mpc_client/README.md`

**Content to add to `运控wbc_hitl.md`:**

```text
Thor:
  1) pnc_gento_thor bringup
  2) cameras (wired topics)
  3) ros2 launch policy_mpc_client ...   # NOT run_wired.sh mpc

PC:
  1) factr_wbc hitl_enable:=true
  2) hitl_dagger

5090: :5557 RTC server

Verify:
  ros2 topic echo /skye/control_mode
  ros2 topic hz /control/trajectory   # AUTONOMOUS only
  takeover → trajectory stops; HUMAN teleop works
```

- [ ] **Step 1: Update docs**

- [ ] **Step 2: Cross-link spec + this plan**

- [ ] **Step 3: Do not commit unless user asks**

---

### Task 8: Integration acceptance (manual, Thor + PC)

- [ ] **Step 1:** Bring up stack per docs; confirm single UDP owner (`ss` shows 3720–3724 owned only by pnc process).

- [ ] **Step 2:** AUTONOMOUS motion tracks policy (compare qualitatively to prior `run_wired.sh mpc`).

- [ ] **Step 3:** `takeover` → `enter_teleop` → HUMAN; no Trajectory publishers fighting.

- [ ] **Step 4:** `return` → Trajectory resumes; no need to restart client.

- [ ] **Step 5:** Rollback smoke: `policy_exec_mode:=bridge_chunk` still builds (optional).

---

## Self-review checklist (plan author)

| Spec requirement | Task |
|------------------|------|
| Independent Thor client ZMQ+obs+RTC+Trajectory | 1–4 |
| Arbiter mode switch TRAJECTORY/JOINT_DIRECT | 5 |
| No JOINT_DIRECT exec for AUTONOMOUS | 5 + 6 |
| Do not co-start wired WBC | 4 scripts + 7 docs |
| Pause requests when not AUTONOMOUS | 2 + 4 |
| Path A rollback | 5 `policy_exec_mode` |
| Docs startup | 7–8 |
| Bridge mode conflict | 6 |

No TBD placeholders in task steps. Large client port is explicitly “copy+patch”, not rewrite.
