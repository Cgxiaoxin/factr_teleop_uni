# HITL DAgger 迁入状态

权威设计仍见 `Skye_ROS_Bridge/docs/HITL_DAgger_集成方案.md`。
本分支已迁入包 [`hitl_dagger`](../../ros2_ws/src/teleop_hitl/hitl_dagger)，话题已对到 `wbc_robot_bridge`。

## 拓扑

```text
/skye/policy_action ──┐
                      ├→ arbiter → /follower/policy_action_chunk
/leader/*/command ────┤→ arbiter → /leader/*/command (HUMAN)
                      └→ wbc_robot_bridge → /control/joint_command
```

- AUTONOMOUS：arbiter 转发整段 `PolicyActionChunk` 到 `/follower/policy_action_chunk`；bridge 按时间线性插值并以 125 Hz 发 `/control/joint_command`（见 `docs/superpowers/specs/2026-11-20-action-chunk-interpolation-design.md`）
- Path B / 调试：单点 `/follower/{side}/command_absolute` 仍为 ZOH；arbiter 可用 `policy_abs_legacy_jointstate:=true` 恢复 30 Hz JointState 流
- HUMAN：arbiter 转发遥操到 `/leader/{side}/command`
- 交接：`/follower/hold_current` ack 后再 `switch_teleop`
- 禁止 policy/client 写 `CONTROLLER_IP` 或 Gento SDK

## 已完成

- 包重命名 `skye_hitl_dagger` → `hitl_dagger`
- `/gento/*` → `/leader|follower/*` 与 hold 服务
- DDS profile 改为 `teleop_bringup`
- 依赖改为 `wbc_robot_bridge` + `teleop_bringup`
- 离线单测（control_mode / policy / chunk / sync 等）

## 启动说明

真机步骤见 [../Dagger/运控wbc_hitl.md](../Dagger/运控wbc_hitl.md)。`factr_wbc.launch.py` 已支持 `hitl_enable:=true`（leader → `/skye/teleop_*`，避免双写 bridge）。

## 现场剩余

1. ~~bringup remap~~：用 `hitl_enable:=true` + 另启 `hitl_dagger.launch.py`（见上）
2. 接 UniJEPA client：`PolicyActionChunk` → `/skye/policy_action`
3. 回归：takeover → sync → teleop → return；recorder mcap
