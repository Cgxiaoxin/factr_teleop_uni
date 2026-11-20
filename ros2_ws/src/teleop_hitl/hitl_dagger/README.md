# hitl_dagger

HITL DAgger arbiter ported from `Skye_ROS_Bridge/skye_hitl_dagger` for
`factr_teleop_gento`. Topics target `wbc_robot_bridge` contracts (see
`docs/wbc_bridge.md` and `docs/design/dagger_port.md`).
Package path: `ros2_ws/src/teleop_hitl/hitl_dagger`.

| Legacy | This package |
|---|---|
| `/gento/{side}_joint_control` | `/leader/{side}/command` |
| `/gento/{side}_joint_control_abs` | `/follower/{side}/command_absolute` |
| `/gento/joint_states` | `/follower/joint_states` (14-DoF) |
| `/gento/hold_current` | `/follower/hold_current` |

Policy still uses `/skye/policy_action` and `/skye/intervention_cmd`.
AUTONOMOUS joints: arbiter forwards `PolicyActionChunk` to
`/follower/policy_action_chunk`; `wbc_robot_bridge` linearly interpolates at
125 Hz onto `/control/joint_command`. Legacy 30 Hz ZOH JointState abs:
`policy_abs_legacy_jointstate:=true` → `/follower/{side}/command_absolute`.
Do not write Gento SDK or `CONTROLLER_IP` from the policy client.
