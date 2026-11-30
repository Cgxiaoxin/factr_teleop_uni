# HITL DAgger 迁入状态

权威设计仍见 `Skye_ROS_Bridge/docs/HITL_DAgger_集成方案.md`。  
**AUTONOMOUS 主路径（2026-11-30）：** Thor `policy_mpc_client` + ZMQ RTC → `/control/trajectory`。  
设计：[../superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md](../superpowers/specs/2026-11-30-hitl-policy-mpc-client-design.md) · 计划：[../superpowers/plans/2026-11-30-hitl-policy-mpc-client.md](../superpowers/plans/2026-11-30-hitl-policy-mpc-client.md)

本分支已迁入包 [`hitl_dagger`](../../ros2_ws/src/teleop_hitl/hitl_dagger)，话题已对到 `wbc_robot_bridge`。

## 拓扑（默认 `policy_exec_mode:=mpc_trajectory`）

```text
[5090] pi05 RTC :5557
         ↕ ZMQ
[Thor] policy_mpc_client → /control/trajectory (INFERENCE, ~30 Hz)
         ▲ gates on /skye/control_mode

[PC] arbiter:
  /skye/teleop_* → HUMAN → /leader/*/command → bridge → /control/joint_command (JOINT_DIRECT)
  switch_control_mode: AUTONOMOUS ↔ TRAJECTORY, HUMAN ↔ JOINT_DIRECT
```

- **AUTONOMOUS（主）：** 观测（joint + 相机）在 Thor client 闭环；arbiter **不**转发 motion chunk 到 bridge
- **HUMAN：** arbiter 转发遥操到 `/leader/{side}/command`；bridge 走相对映射
- **交接：** `/follower/hold_current` ack 后再 `switch_teleop`；takeover 时 client 停 trajectory
- 禁止 policy/client 写 `CONTROLLER_IP` 或并行起 wired 全栈 WBC

## Path A — ROS chunk（次选 / 回退）

`policy_exec_mode:=bridge_chunk` 时恢复：

```text
/skye/policy_action → arbiter → /follower/policy_action_chunk
  → wbc_robot_bridge 线性插值 @ 125 Hz → /control/joint_command (JOINT_DIRECT)
```

- 用于联调、`pub_dummy_policy_chunk`、或与旧 [action-chunk 插值设计](../superpowers/specs/2026-11-20-action-chunk-interpolation-design.md) 对齐
- **非**现场默认 AUTONOMOUS 执行路径；运动品质劣于 MPC trajectory

Path B / 调试：单点 `/follower/{side}/command_absolute` 仍为 ZOH；arbiter 可用 `policy_abs_legacy_jointstate:=true` 恢复 30 Hz JointState 流

## 已完成

- 包重命名 `skye_hitl_dagger` → `hitl_dagger`
- `/gento/*` → `/leader|follower/*` 与 hold 服务
- DDS profile 改为 `teleop_bringup`
- 依赖改为 `wbc_robot_bridge` + `teleop_bringup`
- `hitl_enable` + arbiter 分栈；thor profile `policy_exec_mode: mpc_trajectory`
- 离线单测（control_mode / policy / chunk / sync 等）

## 启动说明

真机步骤见 [../Dagger/运控wbc_hitl.md](../Dagger/运控wbc_hitl.md)。`factr_wbc.launch.py` 已支持 `hitl_enable:=true`（leader → `/skye/teleop_*`，避免双写 bridge）。

## 现场剩余

1. ~~bringup remap~~：用 `hitl_enable:=true` + 另启 `hitl_dagger.launch.py`（见上）
2. ~~UniJEPA ROS chunk 为主执行~~ → **Thor `policy_mpc_client` + 5090 :5557**（主）；UniJEPA/ROS chunk 仅 Path A
3. Task 8 集成验收：takeover → sync → teleop → return；`ros2 topic hz /control/trajectory`；recorder mcap