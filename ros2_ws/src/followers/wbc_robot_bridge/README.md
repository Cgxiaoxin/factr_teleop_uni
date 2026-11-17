# wbc_robot_bridge

FACTR teleop follower adapter for WBC `/control` (no Gento SDK in-process).

- Relative teleop: `/leader/{side}/command` → mapping → `/control/joint_command`
- Absolute (Dagger): `/follower/{side}/command_absolute` → rename only → JointCommand
- Feedback: `/joint_states` → `/follower/{side}/joint_states` (`l_j*` / `r_j*`)

Requires `robot_msgs` from a sourced WBC install. See `docs/wbc_bridge.md`.
