# HITL Thor-centric ZMQ Deploy Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Move HITL control plane (arbiter, bridge, policy client, keyboard) onto Thor; keep FACTR leaders on PC; replace PC↔Thor ROS DDS teleop with bidirectional ZMQ so full AUTONOMOUS↔HUMAN HITL works without cross-distro DDS.

**Architecture:** New `teleop_zmq_gateway` ament package: pure framing codec + Thor server node (ROS↔ZMQ) + PC client node. Thor `hitl_thor.launch.py` composes existing arbiter/bridge/policy_mpc_client/keyboard + gateway(server) + camera topic WARN checker (does not start cameras). PC `factr_leader_zmq.launch.py` runs leaders + gateway(client) only. 5090 policy `:5557` unchanged.

**Tech Stack:** ROS 2 (Thor Jazzy local graph; PC Humble localhost), Python 3.10+, numpy, pyzmq, pytest, existing `hitl_dagger` / `wbc_robot_bridge` / `factr_leader` / `policy_mpc_client`.

**Spec:** `docs/superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md`  
**Related:** `docs/superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md` (MPC semantics unchanged)  
**Field docs to update:** `docs/Dagger/new_启动文档.md`, `docs/Dagger/运控wbc_hitl.md`

## Global Constraints

- Do **not** require cross-host ROS DDS for production HITL teleop/state.
- Do **not** auto-start cameras; only WARN if expected image topics missing.
- Do **not** start a second WBC (`./run_wired.sh mpc`) beside `pnc_gento_thor`.
- Arbiter remains sole owner of `/control/switch_control_mode` in HITL.
- Bridge on Thor uses `auto_switch_control_mode:=false` under HITL.
- PC launch must **not** start arbiter or `wbc_robot_bridge`.
- Default ZMQ bind `tcp://0.0.0.0:5600`; override via launch/env.
- Preserve `/skye/teleop_*` and `/follower/{side}/joint_states` topic contracts so arbiter/leaders stay unchanged.
- Do not commit unless the user asks.
- Prefer TDD for pure codec/watchdog; launch smoke tests where cheap.

---

## File map

| File | Role |
|------|------|
| `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/` | New ament_python package |
| `…/teleop_zmq_gateway/protocol.py` | Frame encode/decode (pure) |
| `…/teleop_zmq_gateway/watchdog.py` | Stale-age helpers (pure) |
| `…/teleop_zmq_gateway/gateway_server_node.py` | Thor: ZMQ bind ↔ `/skye/teleop_*` + `/follower/*/joint_states` |
| `…/teleop_zmq_gateway/gateway_client_node.py` | PC: leaders cmds → ZMQ; ZMQ state → `/follower/*/joint_states` |
| `…/teleop_zmq_gateway/camera_check_node.py` | Periodic topic presence WARN |
| `…/launch/` (none required beyond package) | Optional small helpers |
| `hitl_dagger/launch/hitl_thor.launch.py` | Thor one-shot HITL stack |
| `teleop_bringup/launch/factr_leader_zmq.launch.py` | PC leaders + ZMQ client |
| `teleop_bringup/test/test_factr_leader_zmq_launch.py` | Remap/arg smoke |
| `docs/Dagger/new_启动文档.md` | Replace 3-machine DDS flow |
| `docs/Dagger/运控wbc_hitl.md` | Point primary path to Thor+ZMQ |

---

### Task 1: Pure ZMQ framing codec + watchdog (TDD)

**Files:**
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/package.xml`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/setup.py`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/setup.cfg`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/resource/teleop_zmq_gateway`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/__init__.py`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/protocol.py`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/watchdog.py`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/test/test_protocol.py`
- Create: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/test/test_watchdog.py`

**Interfaces:**
- Consumes: none (stdlib + numpy only in pure modules)
- Produces:
  - `MSG_CMD = 1`, `MSG_STATE = 2`, `MSG_HEARTBEAT = 3` (uint8)
  - `encode_cmd(side: str, t_ns: int, q: np.ndarray, gripper: float) -> bytes`
  - `decode_cmd(blob: bytes) -> CmdFrame` (`side`, `t_ns`, `q` shape `(7,)`, `gripper`)
  - `encode_state(side: str, t_ns: int, names: list[str], positions: np.ndarray) -> bytes`
  - `decode_state(blob: bytes) -> StateFrame`
  - `is_stale(now_ns: int, t_ns: int, max_age_ns: int) -> bool`

Wire format (v1, little-endian):

```text
magic[4]="TZG1" | ver:u8 | type:u8 | side:u8 (0=left,1=right) | t_ns:u64
CMD:   n_q:u8 | q:f32[n_q] | gripper:f32
STATE: n:u8 | positions:f32[n] | name_blob: utf-8 joined by '\0' (or fixed 7-name omit if n==7 and names defaulted)
HEARTBEAT: empty body after header
```

Keep `n_q==7` required for CMD in v1.

- [ ] **Step 1: Scaffold package** (mirror `policy_mpc_client` ament_python; `exec_depend` `python3-zmq`, `python3-numpy`, `rclpy`, `sensor_msgs`)

- [ ] **Step 2: Write failing tests**

```python
import numpy as np
from teleop_zmq_gateway.protocol import encode_cmd, decode_cmd, encode_state, decode_state
from teleop_zmq_gateway.watchdog import is_stale


def test_cmd_roundtrip():
    q = np.linspace(0, 1, 7, dtype=np.float32)
    blob = encode_cmd("left", 123, q, 0.5)
    fr = decode_cmd(blob)
    assert fr.side == "left" and fr.t_ns == 123 and fr.gripper == 0.5
    np.testing.assert_allclose(fr.q, q)


def test_state_roundtrip():
    pos = np.zeros(7, np.float32)
    blob = encode_state("right", 9, ["j0","j1","j2","j3","j4","j5","j6"], pos)
    fr = decode_state(blob)
    assert fr.side == "right" and list(fr.names) == [f"j{i}" for i in range(7)]


def test_stale():
    assert is_stale(1_000_000_000, 0, max_age_ns=500_000_000) is True
    assert is_stale(100, 0, max_age_ns=500_000_000) is False
```

- [ ] **Step 3: Run tests — expect FAIL (import/missing)**

```bash
cd ros2_ws
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src/teleop_hitl/teleop_zmq_gateway:$PYTHONPATH \
  /usr/bin/python3.10 -m pytest src/teleop_hitl/teleop_zmq_gateway/test/test_protocol.py src/teleop_hitl/teleop_zmq_gateway/test/test_watchdog.py -v
```

- [ ] **Step 4: Implement `protocol.py` + `watchdog.py` minimally**

- [ ] **Step 5: Re-run tests — expect PASS**

- [ ] **Step 6: Commit** (only if user asks)

---

### Task 2: Thor gateway server node (ROS ↔ ZMQ)

**Files:**
- Create: `…/teleop_zmq_gateway/gateway_server_node.py`
- Create: `…/scripts/teleop_zmq_server`
- Modify: `setup.py` entry point `teleop_zmq_server = teleop_zmq_gateway.gateway_server_node:main`
- Create: `…/test/test_gateway_server_map.py` (pure helpers if extracted; else light unit on map functions)

**Interfaces:**
- Consumes: Task 1 codec; ZMQ bind endpoint param `zmq_bind` default `tcp://0.0.0.0:5600`
- Produces ROS:
  - Publishes `sensor_msgs/JointState` on `/skye/teleop_action_{left,right}` and `/skye/teleop_gripper_{left,right}` from CMD frames (gripper may be 1-DoF JointState as leaders use today — **match arbiter expectations**: read `control_arbiter_node.py` subscriptions before wiring)
  - Subscribes `/follower/{left,right}/joint_states` (from `wbc_robot_bridge` on Thor) → encode STATE → ZMQ to PC
  - Heartbeat send/recv; drop CMD if `is_stale` beyond `max_cmd_age_ms` (default 100)

**Important:** Inspect arbiter gripper message shape in:

`ros2_ws/src/teleop_hitl/hitl_dagger/hitl_dagger/control_arbiter_node.py`

and leader publish shape in `factr_leader` so gateway does not invent a new schema.

- [ ] **Step 1: Extract small pure `cmd_to_joint_state(...)` / `joint_state_to_state_frame(...)` and unit-test**

- [ ] **Step 2: Implement `GatewayServerNode`**
  - Params: `zmq_bind`, `max_cmd_age_ms`, `state_sides:=['left','right']`
  - Thread or `zmq.Poller` + timer so rclpy spin is not blocked
  - On link idle: stop publishing teleop (or publish nothing new); log WARN throttled

- [ ] **Step 3: Manual smoke (localhost loopback optional in Task 3)**

- [ ] **Step 4: Commit** (if asked)

---

### Task 3: PC gateway client node

**Files:**
- Create: `…/teleop_zmq_gateway/gateway_client_node.py`
- Create: `…/scripts/teleop_zmq_client`
- Modify: `setup.py` entry `teleop_zmq_client = ...:main`
- Create: `…/test/test_gateway_client_map.py`

**Interfaces:**
- Consumes: Task 1; param `thor_zmq` default from env `TELEOP_ZMQ_ENDPOINT` or `tcp://127.0.0.1:5600`
- ROS:
  - Subscribes leader outputs that launch will remap onto internal topics, e.g. `/zmq/teleop_action_{side}`, `/zmq/teleop_gripper_{side}` **or** directly `/skye/teleop_*` on PC (PC-local only; not shared with Thor DDS)
  - Publishes `/follower/{side}/joint_states` from STATE frames for `factr_leader` `/joint_state` remap
- Drop STATE if stale (`max_state_age_ms`, default 100); leader already has follower-expired behavior

- [ ] **Step 1: Unit-test ROS↔frame mappers**

- [ ] **Step 2: Implement client with reconnect** (ZMQ reconnect / linger 0; WARN on disconnect)

- [ ] **Step 3: Local duplex smoke**

```bash
# terminal A (after colcon build + source)
ros2 run teleop_zmq_gateway teleop_zmq_server --ros-args -p zmq_bind:=tcp://127.0.0.1:5600
# terminal B
ros2 run teleop_zmq_gateway teleop_zmq_client --ros-args -p thor_zmq:=tcp://127.0.0.1:5600
# pub fake JointState on client input topic; echo server /skye/teleop_action_left
```

- [ ] **Step 4: Commit** (if asked)

---

### Task 4: Camera presence checker

**Files:**
- Create: `…/teleop_zmq_gateway/camera_check_node.py`
- Create: `…/scripts/camera_topic_check`
- Create: `…/test/test_camera_check.py` (logic: missing list formatting; mock graph if heavy — prefer pure `missing_topics(available, required) -> list`)
- Modify: `setup.py` entry point

**Interfaces:**
- Params: `required_topics` (string array) default the three wired color topics from spec; `grace_sec` default `5.0`; `recheck_period_sec` default `10.0`
- Behavior: after grace, if any missing → `get_logger().warn(...)` throttled; **never** raise / never exit non-zero solely for missing cameras

- [ ] **Step 1: Pure helper + test**

```python
def missing_topics(available: set[str], required: list[str]) -> list[str]:
    return [t for t in required if t not in available]
```

- [ ] **Step 2: Node wraps `node.get_topic_names_and_types()` on timer**

- [ ] **Step 3: Commit** (if asked)

---

### Task 5: Thor `hitl_thor.launch.py`

**Files:**
- Create: `ros2_ws/src/teleop_hitl/hitl_dagger/launch/hitl_thor.launch.py`
- Modify: `hitl_dagger/CMakeLists.txt` or setup install rules so launch is installed (match how `hitl_dagger.launch.py` is installed)
- Optional Modify: `hitl_dagger/package.xml` exec_depend `teleop_zmq_gateway`, `wbc_robot_bridge`, `policy_mpc_client`, `teleop_bringup` (for DDS xml)

**Interfaces:**
- Launch args: `robot_profile`, `inference_endpoint`, `zmq_bind`, `enable_keyboard` (default true), `enable_recorder` (default false), `enable_camera_check` (default true), `enable_bridge` (default true), `enable_policy_client` (default true)
- Compose:
  1. Same FastDDS `SetEnvironmentVariable` pattern as `hitl_dagger.launch.py`
  2. `wbc_robot_bridge` with pairing yaml for thor + `auto_switch_control_mode: false` (copy param pattern from `factr_wbc.launch.py`)
  3. Include or Node `control_arbiter` + optional keyboard/recorder (reuse existing launch pieces via `IncludeLaunchDescription` of `hitl_dagger.launch.py` **or** duplicate Node blocks — prefer Include for arbiter/keyboard to avoid drift)
  4. `IncludeLaunchDescription` `policy_mpc_client.launch.py` with `inference_endpoint`
  5. `teleop_zmq_server` Node
  6. `camera_topic_check` Node if enabled
- **Do not** start `pnc` or cameras
- **Do not** start `factr_leader`

Reuse pairing path from teleop_bringup:

`teleop_bringup/share/.../config/factr_wbc/device_a_wbc_thor.yaml` (same as `factr_wbc.launch.py`)

- [ ] **Step 1: Write launch file**

- [ ] **Step 2: `ros2 launch hitl_dagger hitl_thor.launch.py --show-args` smoke**

- [ ] **Step 3: Commit** (if asked)

---

### Task 6: PC `factr_leader_zmq.launch.py`

**Files:**
- Create: `ros2_ws/src/teleop_bringup/launch/factr_leader_zmq.launch.py`
- Create: `ros2_ws/src/teleop_bringup/test/test_factr_leader_zmq_launch.py`
- Modify: install rules if needed (launch already installed via package)

**Interfaces:**
- Args: `leader_device`, `side`, `thor_zmq`, `sync_diagnostics`, optional clock-sync host (reuse `sync_remote_clock` toward Thor if still needed for stamps)
- Nodes:
  - `factr_leader_{side}` with remaps:
    - `/joint_control` → PC-local topic gateway client subscribes (recommend `/skye/teleop_action_{side}` on PC — localhost only)
    - `/gripper/ctrl` → `/skye/teleop_gripper_{side}`
    - `/joint_state` → `/follower/{side}/joint_states` (published by gateway client)
  - `teleop_zmq_client` with `thor_zmq`
- **No** bridge, **no** arbiter

- [ ] **Step 1: Failing launch expand test** (mirror `test_factr_wbc_launch.py`)

```python
def test_leader_zmq_remaps_and_no_bridge(monkeypatch):
    # expand launch; assert no wbc_robot_bridge node; assert zmq client present;
    # assert joint_control → /skye/teleop_action_left
```

- [ ] **Step 2: Implement launch until test PASS**

- [ ] **Step 3: Commit** (if asked)

---

### Task 7: Docs + field checklist

**Files:**
- Modify: `docs/Dagger/new_启动文档.md` (primary quickstart → 5090 / Thor `hitl_thor` / PC `factr_leader_zmq`; cameras manual + WARN note)
- Modify: `docs/Dagger/运控wbc_hitl.md` (topology diagram; mark old PC `factr_wbc`+`hitl_dagger` as fallback)
- Optional: short pointer in `docs/design/dagger_port.md`

- [ ] **Step 1: Rewrite startup order**

```text
5090: serve_policy :5557
Thor: pnc bringup → (manual cameras) → ros2 launch hitl_dagger hitl_thor.launch.py ...
PC:   ros2 launch teleop_bringup factr_leader_zmq.launch.py thor_zmq:=tcp://<thor>:5600 ...
```

- [ ] **Step 2: Acceptance commands** (`/control/trajectory` hz on Thor; SSH `q/e/w`; ZMQ disconnect note)

- [ ] **Step 3: Commit** (if asked)

---

### Task 8: Hardware acceptance (checklist, not code)

Run on real robots after Thor clone/build.

- [ ] **Step 1:** Thor `colcon build --packages-up-to hitl_dagger teleop_zmq_gateway wbc_robot_bridge policy_mpc_client`
- [ ] **Step 2:** PC build `teleop_bringup factr_leader teleop_zmq_gateway`
- [ ] **Step 3:** AUTONOMOUS moves; arbiter logs `WBC control_mode=TRAJECTORY`
- [ ] **Step 4:** Without cameras → WARN only; with cameras → policy obs OK
- [ ] **Step 5:** SSH `q` → SYNCED → `e` HUMAN drag follow → `w` return
- [ ] **Step 6:** Unplug PC Ethernet briefly → no runaway; timeouts engage

---

## Execution notes

- Prefer implementing Tasks 1→4 on PC first (unit + loopback), then Thor launch integration.
- When cloning on Thor: same repo; source Jazzy + `robot_msgs` + workspace; `ROS_DOMAIN_ID` only needs to be consistent **on Thor** for pnc↔HITL (PC no longer joins that graph for teleop).
- If gripper JointState layout is ambiguous, add a golden fixture captured from a running `factr_leader` publish in tests.
