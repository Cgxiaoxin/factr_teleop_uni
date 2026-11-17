# HITL DAgger 迁入状态

权威设计仍见 `Skye_ROS_Bridge/docs/HITL_DAgger_集成方案.md`。
本分支已迁入包 [`hitl_dagger`](../../ros2_ws/src/teleop_hitl/hitl_dagger)，话题已对到 `wbc_robot_bridge`。

## 拓扑

```text
/skye/policy_action ──┐
/leader/*/command ────┤→ control_arbiter → bridge 相对或绝对入口
                      └→ wbc_robot_bridge → /control/joint_command
```

- AUTONOMOUS：arbiter 写 `/follower/{side}/command_absolute`
- HUMAN：arbiter 转发遥操到 `/leader/{side}/command`
- 交接：`/follower/hold_current` ack 后再 `switch_teleop`
- 禁止 policy/client 写 `CONTROLLER_IP` 或 Gento SDK

## 已完成

- 包重命名 `skye_hitl_dagger` → `hitl_dagger`
- `/gento/*` → `/leader|follower/*` 与 hold 服务
- DDS profile 改为 `teleop_bringup`
- 依赖改为 `wbc_robot_bridge` + `teleop_bringup`
- 离线单测（control_mode / policy / chunk / sync 等）

## 现场剩余

1. bringup：`factr_wbc.launch.py` + `hitl_dagger.launch.py`（leader 命令经 arbiter 时需 remap，避免双写 bridge）
2. 接 UniJEPA client：`PolicyActionChunk` → `/skye/policy_action`
3. 回归：takeover → sync → teleop → return；recorder mcap
