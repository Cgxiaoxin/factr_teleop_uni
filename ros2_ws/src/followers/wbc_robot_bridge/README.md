# wbc_robot_bridge

FACTR teleop follower adapter for WBC `/control` (no Gento SDK in-process).

- Relative teleop: `/leader/{side}/command` → mapping → `/control/joint_command`
- Absolute Path B: `/follower/{side}/command_absolute` → ZOH re-send @ `publish_rate_hz`
- Absolute Path A: `/follower/policy_action_chunk` → linear interp @ 125 Hz → JointCommand
  (`interpolate_action_chunk`, rollback `:=false`)
- Feedback: `/joint_states` → `/follower/{side}/joint_states` (`l_j*` / `r_j*`)

HITL / DAgger: set `auto_switch_control_mode:=false` so the arbiter owns `switch_control_mode` (wired via `factr_wbc.launch.py` when `hitl_enable:=true`).

Requires `robot_msgs` from a sourced WBC install. Field startup: `docs/运控wbc_teleop.md`; C++ `/control`: `docs/C++/ros2_node.md`.
