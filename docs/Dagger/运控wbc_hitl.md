# 运控 WBC + HITL DAgger 启动说明

面向当前分支：`FACTR` + `wbc_robot_bridge` + Thor 上 **C++ `/control`**，再叠加 `hitl_dagger` 仲裁。  
**不走**进程内 Gento SDK。纯遥操见 [../运控wbc_teleop.md](../运控wbc_teleop.md)；迁入状态见 [../design/dagger_port.md](../design/dagger_port.md)。

## `hitl_enable` remap 改了什么？

`factr_wbc.launch.py` 参数 **`hitl_enable`**（默认 `false`）只改 **FACTR leader 的出口话题**，不启动 arbiter：

| Leader 内部话题 | `hitl_enable:=false`（纯遥操） | `hitl_enable:=true`（HITL） |
|---|---|---|
| `/joint_control` | `/leader/{side}/command` → bridge | `/skye/teleop_action_{side}` → **arbiter** |
| `/gripper/ctrl` | `/leader/{side}/gripper_command` → bridge | `/skye/teleop_gripper_{side}` → **arbiter** |

HITL 时 arbiter 再写 bridge 入口：

- HUMAN：`/leader/{side}/command`、`/leader/{side}/gripper_command`
- AUTONOMOUS：`/follower/policy_action_chunk`（bridge 125 Hz 插值）

**硬约束：** 任意时刻只有 bridge 写 `/control/joint_command`；HITL on 时只有 arbiter 写 `/leader/*/command`，避免 leader 与 arbiter 双写。

```text
HITL on:
  FACTR ──► /skye/teleop_action_* ──► arbiter ──► /leader/*/command ──► bridge ──► /control
  Policy ─► /skye/policy_action ─────► arbiter ──► /follower/policy_action_chunk ─┘
```

## 前置

与纯遥操相同：

1. Thor：`pnc_gento_thor bringup`，`/control` 为 **active**
2. 主臂 PC：已 source Humble、WBC `robot_msgs`、本仓 `install/setup.bash`
3. 建议先确认 **纯遥操**（`hitl_enable:=false`）能 sync / teleop

构建（若尚未编过 `hitl_dagger`）：

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
colcon build --symlink-install --packages-up-to teleop_bringup hitl_dagger
source install/setup.bash
```

## 启动（主臂 PC）

### 终端 A — leaders + bridge（HITL remap）

```bash
export SIDE=dual   # 或 left / right
export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 若 clock-sync 需要

ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a \
  side:=$SIDE \
  connect_on_startup:=true \
  sync_diagnostics:=true \
  hitl_enable:=true
```

期望：`[factr_wbc] hitl_enable=true: leader commands remapped to /skye/teleop_...`；bridge `WBC JOINT_DIRECT ready`；leaders `IDLE`。

### 终端 B — arbiter（+ 可选 recorder / 键盘）

```bash
ros2 launch hitl_dagger hitl_dagger.launch.py \
  robot_profile:=thor \
  enable_recorder:=false
# 录 mcap：enable_recorder:=true recorder_output_dir:=/tmp/hitl_bags
```

`robot_profile` 须与 pairing / bridge 机台一致（`thor` / `orin`）。

### 终端 C — 假策略（联调；真 UniJEPA 则发同一话题）

```bash
ros2 run hitl_dagger pub_dummy_policy_chunk
# 真策略：PolicyActionChunk → /skye/policy_action
```

### 观察

```bash
ros2 topic echo /skye/control_mode
# 初始期望：mode=AUTONOMOUS（有策略/chunk 时 source≈policy）

ros2 topic info /leader/left/command
# Publisher 应为 control_arbiter（HITL on），不应再有 factr_leader_*
```

## 接管 / 交还

| 动作 | topic | 键盘（`hitl_keyboard`） | 期望 |
|---|---|---|---|
| 同步（接管第一步） | `takeover` | `q` | `HANDOVER_SYNC`；等两侧 `SYNCED` |
| 进入遥操 | `enter_teleop` | `e` | `HUMAN`；主臂可改轨迹 |
| 交还策略 | `return` | `w` | `AUTONOMOUS` |

```bash
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String "{data: 'takeover'}"
# 确认 /teleop/state 与姿态安全、两侧 SYNCED 后：
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String "{data: 'enter_teleop'}"
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String "{data: 'return'}"
```

独立键盘（可选）：`ros2 run hitl_dagger hitl_keyboard`（须占用一个带 tty 的终端）。

## 验收清单

1. `hitl_enable:=true` 时 `/leader/*/command` 发布者只有 arbiter  
2. dummy / 真策略下能 `AUTONOMOUS` 跟 chunk（从臂有运动或 hold 末步）  
3. `takeover` → `SYNCED` → `enter_teleop` → `HUMAN` 可遥操  
4. `return` → `AUTONOMOUS`  
5. （可选）`enable_recorder:=true`，bag 含 `/skye/control_mode` 与相关 command 话题  

## 离线单测

Humble 需要 **Python 3.10**（系统 `/usr/bin/python3.10`）。conda 的 3.13 + 自动加载的 `launch_testing` 插件会报错，不要用 base 环境的 `python`。

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash   # 若已 build hitl_dagger

PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src/teleop_hitl/hitl_dagger:$PYTHONPATH \
  /usr/bin/python3.10 -m pytest src/teleop_hitl/hitl_dagger/test -v
```

## 常见问题

| 现象 | 处理 |
|---|---|
| 遥操不动 / 双写 | 确认 A 终端用了 `hitl_enable:=true`，且 B 已起 arbiter |
| AUTONOMOUS 无运动 | 起 dummy/真策略；看 `/skye/policy_action`、`/follower/policy_action_chunk` |
| `Package 'hitl_dagger' not found` | `colcon build --packages-up-to hitl_dagger` 后 `source install/setup.bash` |
| 仍想纯遥操 | `hitl_enable:=false`，**不要**起 arbiter |

## 相关文件

- `teleop_bringup/launch/factr_wbc.launch.py` — `hitl_enable` remap  
- `teleop_hitl/hitl_dagger/launch/hitl_dagger.launch.py` — arbiter / keyboard / recorder  
- [../C++/ros2_node.md](../C++/ros2_node.md) — Thor `/control` 接口  
- [../design/dagger_port.md](../design/dagger_port.md) — 迁入与剩余联调项  
