# 运控 WBC + HITL DAgger 启动说明

面向当前分支：`FACTR` + `wbc_robot_bridge` + Thor 上 **C++ `/control`**，再叠加 `hitl_dagger` 仲裁；**AUTONOMOUS 默认** Thor 侧 **`policy_mpc_client`**（ZMQ RTC → `/control/trajectory`，非 bridge chunk）。  
**不走**进程内 Gento SDK，**勿**与 `pnc_gento_thor` 并行跑 `./run_wired.sh mpc`。  
设计：[../superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md](../superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md) · 实施计划：[../superpowers/plans/2026-11-30-hitl-policy-mpc-client.md](../superpowers/plans/2026-11-30-hitl-policy-mpc-client.md)  
纯遥操见 [../运控wbc_teleop.md](../运控wbc_teleop.md)；迁入状态见 [../design/dagger_port.md](../design/dagger_port.md)。

## `hitl_enable` remap 改了什么？

`factr_wbc.launch.py` 参数 **`hitl_enable`**（默认 `false`）只改 **FACTR leader 的出口话题**，不启动 arbiter：

| Leader 内部话题 | `hitl_enable:=false`（纯遥操） | `hitl_enable:=true`（HITL） |
|---|---|---|
| `/joint_control` | `/leader/{side}/command` → bridge | `/skye/teleop_action_{side}` → **arbiter** |
| `/gripper/ctrl` | `/leader/{side}/gripper_command` → bridge | `/skye/teleop_gripper_{side}` → **arbiter** |

HITL 时 arbiter 再写 bridge 入口：

- HUMAN：`/leader/{side}/command`、`/leader/{side}/gripper_command`
- AUTONOMOUS（`policy_exec_mode:=mpc_trajectory`，thor 默认）：Thor `policy_mpc_client` → `/control/trajectory`；arbiter 切 `TRAJECTORY`，**不写** `/follower/policy_action_chunk`
- 回退 Path A：`policy_exec_mode:=bridge_chunk` → `/follower/policy_action_chunk`（bridge 125 Hz 插值）

**硬约束：** 任意时刻只有 bridge 写 `/control/joint_command`；HITL on 时只有 arbiter 写 `/leader/*/command`，避免 leader 与 arbiter 双写。

```text
HITL on (MPC 默认):
  FACTR ──► /skye/teleop_action_* ──► arbiter ──► /leader/*/command ──► bridge ──► /control/joint_command (HUMAN)
  Thor policy_mpc_client ──ZMQ :5557──► /control/trajectory (AUTONOMOUS, arbiter 已切 TRAJECTORY)
  /skye/control_mode ──► client 门控（非 AUTONOMOUS 停发 trajectory / 停 apply）
```

## 推荐拓扑（Thor 收拢 + PC ZMQ，2026-11-30）

跨机遥操改 ZMQ，避免 Humble↔Jazzy DDS。详见 [new_启动文档.md](./new_启动文档.md) 与
[../superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md](../superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md)。

```text
5090:  serve_policy :5557
Thor:  pnc → (手动相机) → ros2 launch hitl_dagger hitl_thor.launch.py
PC:    ros2 launch teleop_bringup factr_leader_zmq.launch.py thor_zmq:=tcp://<thor>:5600
```

## 旧三机 DDS 启动速查（fallback）

```text
5090:
  pi05 RTC policy server 监听 :5557（INFERENCE_ENDPOINT）

Thor:
  1) pnc_gento_thor bringup — /control active
  2) cameras（wired 同名话题：head_d435 / left_wrist_d405 / right_wrist_d405）
  3) ros2 launch policy_mpc_client policy_mpc_client.launch.py
     # 或 scripts/run_policy_mpc_client.sh
     # 禁止: ./run_wired.sh mpc（会起第二套 WBC）

PC:
  1) ros2 launch teleop_bringup factr_wbc.launch.py … hitl_enable:=true
  2) ros2 launch hitl_dagger hitl_dagger.launch.py robot_profile:=thor
```

## 前置

与纯遥操相同：

1. Thor：`pnc_gento_thor bringup`，`/control` 为 **active**（UDP 3720–3724 仅 pnc 占用）
2. 主臂 PC：已 source Humble、WBC `robot_msgs`、本仓 `install/setup.bash`
3. 5090 策略机：`INFERENCE_ENDPOINT` 指向 `:5557`
4. 建议先确认 **纯遥操**（`hitl_enable:=false`）能 sync / teleop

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

### Thor — `policy_mpc_client`（AUTONOMOUS 执行，非 PC 上起）

在 Thor 已 source Jazzy（或机载 ROS）+ `robot_msgs` + 本仓 `install/setup.bash` 后：

```bash
# 环境变量与 wired 一致：INFERENCE_ENDPOINT=tcp://<5090-ip>:5557 等
ros2 launch policy_mpc_client policy_mpc_client.launch.py
# 勿使用 ./run_wired.sh mpc
```

MPC 路径**不需要** `pub_dummy_policy_chunk` / `/skye/policy_action`。

**Path A 联调（仅 `policy_exec_mode:=bridge_chunk`）：**

```bash
ros2 run hitl_dagger pub_dummy_policy_chunk
```

### 观察与现场验收

```bash
ros2 topic echo /skye/control_mode
# AUTONOMOUS 时期望 arbiter 已切 WBC TRAJECTORY

ros2 topic hz /control/trajectory
# 仅 AUTONOMOUS 有 ~30 Hz（INFERENCE）；takeover 后应停发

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

1. `hitl_enable:=true` 时 `/leader/*/command` 发布者只有 arbiter；bridge **未**在 HITL 下抢 `JOINT_DIRECT`（`auto_switch_control_mode:=false`）
2. `AUTONOMOUS`：`/control/trajectory` 有稳定发布（约 30 Hz）；无第二 WBC 进程占 UDP
3. `takeover` → `/control/trajectory` **停止** → `SYNCED` → `enter_teleop` → `HUMAN` 遥操正常  
4. `return` → `AUTONOMOUS`，trajectory 恢复，无需重启 client  
5. （可选）`enable_recorder:=true`，bag 含 `/skye/control_mode`、trajectory / joint_command  
6. Path A 回退：`policy_exec_mode:=bridge_chunk` + dummy chunk 仍可动（调试）  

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
| AUTONOMOUS 无运动 | 查 5090 `:5557`、Thor `policy_mpc_client` 日志、`/skye/control_mode==AUTONOMOUS`、`/control/trajectory`；Path A 才看 chunk 话题 |
| `Package 'hitl_dagger' not found` | `colcon build --packages-up-to hitl_dagger` 后 `source install/setup.bash` |
| 仍想纯遥操 | `hitl_enable:=false`，**不要**起 arbiter |

## 相关文件

- `teleop_bringup/launch/factr_wbc.launch.py` — `hitl_enable` remap  
- `teleop_hitl/hitl_dagger/launch/hitl_dagger.launch.py` — arbiter / keyboard / recorder  
- [../C++/ros2_node.md](../C++/ros2_node.md) — Thor `/control` 接口  
- [../design/dagger_port.md](../design/dagger_port.md) — 迁入与 Path A/B  
- `teleop_hitl/policy_mpc_client/` — Thor ZMQ RTC 客户端（见包内 README）  
- [../superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md](../superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md)  
- [../superpowers/plans/2026-11-30-hitl-policy-mpc-client.md](../superpowers/plans/2026-11-30-hitl-policy-mpc-client.md)  
