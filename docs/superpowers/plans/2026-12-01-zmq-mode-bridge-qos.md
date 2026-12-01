# ZMQ Mode Bridge + QoS/Freshness Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让 Thor HITL（arbiter）与 PC FACTR leaders 在纯 ZMQ 路径上完成 `takeover → switch_sync → SYNCED → enter_teleop`，并消除 `drop stale state` / QoS 不匹配导致的「缺少新鲜的大臂关节状态」。

**Architecture:** 在现有 `TZG1` 帧上**增量**增加 `MSG_TOPIC`（字符串话题桥），Thor→PC 桥 `/mode/switch_*`，PC→Thor 桥 `/teleop/state` 与 `/leader_arm/{side}/sync_progress`。STATE 路径改为：线龄用发送墙钟、本机发布用本地 stamp + **RELIABLE** QoS，与 `factr_leader.state_qos()` 对齐。不恢复跨机 DDS 作为主路径。

**Tech Stack:** ROS 2 Humble (PC) / Jazzy (Thor), `teleop_zmq_gateway`, pyzmq, `std_msgs/String`, `sensor_msgs/JointState`, pytest.

## Global Constraints

- 协议保持 `magic=TZG1`、`VERSION=1`；只**增加** `MSG_TOPIC=4`，不改 CMD/STATE/HEARTBEAT 布局。
- 生产路径**禁止**依赖 Humble↔Jazzy 跨机 DDS 传 teleop/mode。
- PC launch 仍为 `factr_leader_zmq.launch.py`（无 arbiter）；Thor 仍为 `hitl_thor.launch.py`。
- 每个 Task 结束若用户要求则 commit；本计划默认**每个 Task 都写好 commit 命令，执行时按用户规则「仅在明确要求时 commit」——用户本次已说「记得提醒提 commit」，实现过程中每个 Task 完成后主动提醒用户确认是否 commit**。
- 单 ROUTER `client_id`：同一时刻只服务最后一个 DEALER（与现状一致）；文档注明勿另开探测占用 5600。

## Problem → Fix Map（本计划修什么）

| 现场现象 | 根因 | 本计划修复 |
|----------|------|------------|
| Thor `takeover` 后 `HANDOVER_SYNC`，PC leader 仍 `IDLE` | `/mode/switch_sync` 只在 Thor 发，ZMQ 未桥，PC 无订阅者收到 | Task 2–4：`MSG_TOPIC` Thor→PC |
| PC 手动 `switch_sync` →「缺少新鲜的大臂关节状态」 | STATE 被 `max_state_age_ms=100` 丢弃，或 BEST_EFFORT 发、RELIABLE 收 | Task 1：时效；Task 5：QoS |
| Arbiter 等不到 `SYNCED` / 无法停 `switch_sync` 重发 | `/teleop/state`、`sync_progress` 在 PC，Thor arbiter 听不到 | Task 2–4：PC→Thor 状态桥 |
| Acceptance `q → SYNCED → e` 失败 | 以上叠加 | Task 6：联调与文档 |

---

## File Map

| File | Role |
|------|------|
| `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/protocol.py` | 增加 `MSG_TOPIC` + encode/decode |
| `…/ros_map.py` | TOPIC id ↔ ROS topic 名；STATE 发送时 `t_ns` 策略 helper |
| `…/gateway_server_node.py` | 订 `/mode/switch_*`→ZMQ；收 TOPIC→发 `/teleop/state`、`sync_progress`；STATE 用发送墙钟 |
| `…/gateway_client_node.py` | 收 TOPIC→发 `/mode/switch_*`；订 `/teleop/state`、`sync_progress`→ZMQ；STATE 本地 stamp + RELIABLE |
| `…/test/test_protocol.py` | TOPIC roundtrip |
| `…/test/test_ros_map.py` | topic id 映射 / stamp helper |
| `docs/Dagger/new_启动文档.md` | 验收步骤：无需 PC 手发 `switch_sync` |
| `docs/superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md` | 补 6.x mode/status 桥（短段落） |

---

### Task 1: STATE 时效策略（先消 `drop stale` / fresh follower）

**Files:**
- Modify: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/gateway_server_node.py`
- Modify: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/gateway_client_node.py`
- Modify: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/ros_map.py`
- Test: `ros2_ws/src/teleop_hitl/teleop_zmq_gateway/test/test_ros_map.py`（新建若不存在则创建）

**Interfaces:**
- Consumes: 现有 `encode_state` / `decode_state` / `is_stale`
- Produces:
  - `wire_state_t_ns(now_ns: int) -> int` — ZMQ STATE 头里的 `t_ns` **一律为发送端 `time.time_ns()`**（测线龄，不测从臂控制器内部延迟）
  - Client 发布 `/follower/{side}/joint_states` 时：`header.stamp = node.get_clock().now()`（满足 leader `_fresh_follower` 的 stamp_age），positions 仍用帧内数据
  - 默认 `max_state_age_ms` 提到 **250**（参数默认；launch 可覆盖）——覆盖小幅钟差 + 调度抖动；线龄仍用发送墙钟

**Why:** 当前用 Thor JointState stamp 与 PC 墙钟比，钟差/调度 >100ms 就全丢；即便 ZMQ 放行，leader 仍用 stamp_age 拒收。

- [ ] **Step 1: 写失败测试（stamp helper）**

```python
# test/test_ros_map.py
from teleop_zmq_gateway.ros_map import choose_state_wire_t_ns, choose_publish_stamp_ns

def test_wire_t_ns_uses_send_clock_not_source_stamp():
    source_stamp_ns = 1_000
    send_ns = 5_000_000_000
    assert choose_state_wire_t_ns(source_stamp_ns, send_ns) == send_ns

def test_publish_stamp_uses_local_now():
    frame_t_ns = 5_000_000_000
    local_now = 5_000_100_000
    assert choose_publish_stamp_ns(frame_t_ns, local_now) == local_now
```

- [ ] **Step 2: 跑测确认 FAIL**

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
PYTHONPATH=src/teleop_hitl/teleop_zmq_gateway:$PYTHONPATH \
/usr/bin/python3 -m pytest src/teleop_hitl/teleop_zmq_gateway/test/test_ros_map.py -v
```

Expected: FAIL import / missing functions

- [ ] **Step 3: 实现 helper + 改 server/client**

`ros_map.py` 增加：

```python
def choose_state_wire_t_ns(source_stamp_ns: int, send_ns: int) -> int:
    """ZMQ STATE header age is transport age; ignore source controller stamp."""
    del source_stamp_ns
    return int(send_ns)

def choose_publish_stamp_ns(frame_t_ns: int, local_now_ns: int) -> int:
    """PC leader freshness uses local ROS/wall stamp, not Thor stamp."""
    del frame_t_ns
    return int(local_now_ns)
```

Server `_on_follower_state`：在 `encode_state` 前：

```python
source_ns = stamp_to_ns(int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))
t_ns = choose_state_wire_t_ns(source_ns, time.time_ns())
# encode_state(..., t_ns, names, positions)
```

Client `_poll_zmq` STATE 分支：通过 `is_stale(now, frame.t_ns, ...)` 后：

```python
pub_ns = choose_publish_stamp_ns(frame.t_ns, time.time_ns())
sec, nsec = ns_to_stamp(pub_ns)
msg.header.stamp.sec = sec
msg.header.stamp.nanosec = nsec
```

Client / server 参数默认：`max_state_age_ms` / 文档默认改为 `250.0`（仅 client 的 state；server `max_cmd_age_ms` 可同改为 250 保持对称）。

- [ ] **Step 4: 跑测 PASS**

同 Step 2 命令；Expected: PASS

- [ ] **Step 5: 提醒 commit**

```bash
git add ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/ros_map.py \
  ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/gateway_server_node.py \
  ros2_ws/src/teleop_hitl/teleop_zmq_gateway/teleop_zmq_gateway/gateway_client_node.py \
  ros2_ws/src/teleop_hitl/teleop_zmq_gateway/test/test_ros_map.py
git commit -m "$(cat <<'EOF'
fix(zmq): use send/local clocks for STATE age so sync gets fresh follower

EOF
)"
```

---

### Task 2: 协议 `MSG_TOPIC` + topic id 表

**Files:**
- Modify: `…/protocol.py`
- Modify: `…/ros_map.py`
- Modify: `…/test/test_protocol.py`
- Modify: `…/test/test_ros_map.py`

**Interfaces:**
- Consumes: 现有 header `Struct("<4sBBBQ")`
- Produces:
  - `MSG_TOPIC = 4`
  - `TopicFrame(side: str, t_ns: int, topic_id: int, data: str, msg_type=MSG_TOPIC)`
  - `encode_topic(side: str, t_ns: int, topic_id: int, data: str) -> bytes`
  - `decode_topic(blob: bytes) -> TopicFrame`
  - Body: `topic_id:u8 | n:u16 | utf-8[n]`（`n` 上限 1024）
  - Topic IDs（`ros_map.py` 常量）:

```python
TOPIC_MODE_SWITCH_SYNC = 1      # /mode/switch_sync
TOPIC_MODE_SWITCH_TELEOP = 2    # /mode/switch_teleop
TOPIC_MODE_SWITCH_STOP = 3      # /mode/switch_stop
TOPIC_TELEOP_STATE = 4          # /teleop/state
TOPIC_SYNC_PROGRESS = 5         # /leader_arm/{side}/sync_progress  (side 有效)
```

- Direction 约定（代码注释 + 单测断言映射表）：
  - Thor→PC: ids 1–3
  - PC→Thor: ids 4–5

- [ ] **Step 1: 失败测试**

```python
# test_protocol.py
from teleop_zmq_gateway.protocol import MSG_TOPIC, encode_topic, decode_topic

def test_topic_roundtrip():
    blob = encode_topic("left", 99, 4, "SYNCED")
    fr = decode_topic(blob)
    assert fr.msg_type == MSG_TOPIC
    assert fr.side == "left" and fr.t_ns == 99 and fr.topic_id == 4
    assert fr.data == "SYNCED"

def test_topic_rejects_oversized():
    try:
        encode_topic("left", 1, 1, "x" * 2000)
        assert False, "expected ValueError"
    except ValueError:
        pass
```

```python
# test_ros_map.py
from teleop_zmq_gateway.ros_map import (
    TOPIC_MODE_SWITCH_SYNC,
    topic_id_to_ros_path,
    ros_path_to_topic_id,
)

def test_mode_sync_path():
    assert topic_id_to_ros_path(TOPIC_MODE_SWITCH_SYNC, "left") == "/mode/switch_sync"
    assert ros_path_to_topic_id("/mode/switch_sync") == (TOPIC_MODE_SWITCH_SYNC, "left")

def test_sync_progress_path():
    assert topic_id_to_ros_path(5, "right") == "/leader_arm/right/sync_progress"
```

- [ ] **Step 2: 跑测 FAIL → 实现 encode/decode + 映射 → PASS**

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
PYTHONPATH=src/teleop_hitl/teleop_zmq_gateway:$PYTHONPATH \
/usr/bin/python3 -m pytest \
  src/teleop_hitl/teleop_zmq_gateway/test/test_protocol.py \
  src/teleop_hitl/teleop_zmq_gateway/test/test_ros_map.py -v
```

- [ ] **Step 3: 提醒 commit**

```bash
git commit -m "$(cat <<'EOF'
feat(zmq): add MSG_TOPIC framing for mode and teleop state bridge

EOF
)"
```

---

### Task 3: Thor `gateway_server_node` 接入 TOPIC

**Files:**
- Modify: `…/gateway_server_node.py`

**Interfaces:**
- Consumes: Task 2 codec + topic ids
- Produces:
  - Sub `/mode/switch_sync|teleop|stop`（`event_qos` 等价：RELIABLE depth 10）→ `encode_topic` → `_send_to_client`
  - 对 `switch_*`：payload 必须原样转发 `msg.data`（leader 校验 `data == "switch_sync"` 等）
  - Recv `MSG_TOPIC`：id4 → pub `/teleop/state`（TRANSIENT_LOCAL + RELIABLE，匹配 leader `latched_state_qos`）；id5 → pub `/leader_arm/{side}/sync_progress`（RELIABLE）
  - 未知 `topic_id`：throttled WARN，丢弃
  - `MSG_TOPIC` **不做** 100ms stale drop（事件稀疏；可选仅丢 `age > 2s` 防重放，默认 `max_topic_age_ms:=2000`）

- [ ] **Step 1: 实现订阅回调与 poll 分支**（最小改动，保持现有 CMD/STATE/HB）

伪代码要点：

```python
def _on_mode(self, topic_id: int, msg: String) -> None:
    if not self._link_up():
        return
    blob = encode_topic("left", time.time_ns(), topic_id, msg.data)
    self._send_to_client(blob)

# in _poll_zmq after decode type:
elif msg_type == MSG_TOPIC:
    frame = decode_topic(blob)
    if is_stale(now, frame.t_ns, self._max_topic_age_ns):
        warn drop; continue
    self._publish_topic_frame(frame)
```

- [ ] **Step 2: 本地单测无法 spin ROS 时，抽 `_dispatch_topic_frame(frame) -> ("teleop/state"|path, data)` 纯函数测映射**（放 `ros_map` 或 server 旁 helper）

- [ ] **Step 3: 提醒 commit**

```bash
git commit -m "$(cat <<'EOF'
feat(zmq): bridge mode commands and leader status on Thor gateway server

EOF
)"
```

---

### Task 4: PC `gateway_client_node` 接入 TOPIC

**Files:**
- Modify: `…/gateway_client_node.py`

**Interfaces:**
- Consumes: Task 2
- Produces:
  - Recv `MSG_TOPIC` ids 1–3 → pub `/mode/switch_sync|teleop|stop`（RELIABLE depth 10）
  - Sub `/teleop/state`（与 leader 相同 latched QoS：RELIABLE + TRANSIENT_LOCAL）→ ZMQ id4；`side` 固定 `"left"`（全局话题）
  - Sub `/leader_arm/left/sync_progress` 与 `/leader_arm/right/sync_progress` → ZMQ id5 + 对应 side  
    （注意 PC launch remap：leader 发的是 `/{side}_leader_arm/...` **还是** `/leader_arm/{side}/...`？）

**Remap check（实现前必读 launch）：**

`factr_leader_zmq.launch.py` 当前 remap：

```python
("/leader_arm/current_state", f"/{side}_leader_arm/current_state"),
```

`sync_progress` 在 `ros_driver.py` 发布名为 `/leader_arm/{side}/sync_progress`（带 side 在路径里）。确认 **无 remap** 时 client 订：

- `/leader_arm/left/sync_progress`
- `/leader_arm/right/sync_progress`

若现场 `ros2 topic list` 只有 `left_leader_arm/...`，则以 list 为准改订阅名（实现时 `ros2 topic list | grep sync_progress` 验一次）。

- [ ] **Step 1: 实现 pub/sub + poll 分支**

- [ ] **Step 2: 提醒 commit**

```bash
git commit -m "$(cat <<'EOF'
feat(zmq): bridge mode and teleop state on PC gateway client

EOF
)"
```

---

### Task 5: STATE / CMD QoS 与 leader 对齐

**Files:**
- Modify: `…/gateway_client_node.py`（`STATE_QOS`）
- Modify: `…/gateway_server_node.py`（订阅 follower 的 `STATE_QOS` 保持 BEST_EFFORT 可收 Thor bridge；**发布** teleop cmd 已是 BEST_EFFORT，与 leader `command_qos` 一致，勿改）
- 可选 Modify: `factr_leader` **不改**（避免牵动非 ZMQ 路径）；只改 gateway 发布端

**规则：**

| 话题 | 发布端 | 订阅端 | 目标 QoS |
|------|--------|--------|----------|
| `/follower/{side}/joint_states`（PC） | zmq client | factr_leader `state_qos` | **RELIABLE**, depth 1 |
| `/skye/teleop_action_*`（双方） | leader / server | arbiter 等 | 保持 **BEST_EFFORT** |
| `/mode/switch_*` | zmq client | leader `event_qos` | **RELIABLE**, depth 10 |
| `/teleop/state`（Thor） | zmq server | arbiter latched | **RELIABLE + TRANSIENT_LOCAL** |

- [ ] **Step 1: 改 client `STATE_QOS` 为 RELIABLE**

```python
STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
)
```

- [ ] **Step 2: 确认不再出现** `requesting incompatible QoS ... RELIABILITY`（PC 终端）

- [ ] **Step 3: 提醒 commit**

```bash
git commit -m "$(cat <<'EOF'
fix(zmq): publish follower JointState with RELIABLE to match factr_leader

EOF
)"
```

---

### Task 6: 文档 + 现场验收

**Files:**
- Modify: `docs/Dagger/new_启动文档.md`
- Modify: `docs/superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md`（§6 增加 6.6 Mode/Status bridge 短节）

**文档要点：**

- ZMQ 现桥：CMD、STATE、HB、**mode switch**、**teleop/state**、**sync_progress**
- 验收：Thor `q` 后 PC leader 应离开 IDLE 并抬臂；**不必**再 PC 手发 `/mode/switch_sync`
- 若仍 `drop stale`：查 clock-sync、是否有第二 DEALER 抢 `client_id`
- 编译：PC + Thor 均需 `colcon build --packages-select teleop_zmq_gateway` 后 restart launch

**验收清单：**

```bash
# Thor
ros2 topic echo /skye/control_mode --once   # takeover 后 HANDOVER_SYNC
# PC（takeover 后数秒内，勿手发 sync）
# leader 日志出现 TELEOP_SYNCING / SYNCED，不再 IDLE
# 不再刷 drop stale state
ros2 topic hz /follower/left/joint_states   # 应有频率
# Thor
ros2 topic echo /teleop/state --once        # 应出现 PC leader 状态串
```

- [ ] **Step 1: 改文档**
- [ ] **Step 2: 双机 rebuild + 重启 `hitl_thor` + `factr_leader_zmq`**
- [ ] **Step 3: 跑验收清单**
- [ ] **Step 4: 提醒 commit**

```bash
git commit -m "$(cat <<'EOF'
docs: document ZMQ mode/status bridge and sync acceptance path

EOF
)"
```

---

## Out of Scope（刻意不做）

- 多 DEALER 负载均衡 / 多操作台
- 把 arbiter 迁回 PC
- 修改 `factr_leader` 内部 `_fresh_follower` 阈值
- 跨机 DDS 兼容层

## Spec Coverage

- Design §6.2–6.3 teleop/state：已有；本计划补 mode + status（原 acceptance §10.3 隐含依赖）
- Design §10.3 `q → SYNCED → e`：Task 1–5 全部满足后可达
- 原 deploy plan 未写 mode 桥：属缺口修复，非推翻架构

## Execution Handoff

Plan 已保存到 `docs/superpowers/plans/2026-12-01-zmq-mode-bridge-qos.md`。

**执行选项：**

1. **Subagent-Driven（推荐）** — 每 Task 新 subagent，Task 间 review  
2. **Inline Execution** — 本会话按 Task 连续实现并设检查点  

选哪个？每个 Task 结束后我会**提醒你提 commit**（你确认后我再执行 `git commit`）。
