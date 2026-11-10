# SPDX-License-Identifier: Apache-2.0
# Loaded by install/setup.bash; set SIDE=left, right, or dual to match launch.
# Keep the operator's sync command while displaying feedback in this terminal.
ros2() {
  if [[ $# -eq 6 && "$1" == topic && "$2" == pub && "$3" == --once &&
        "$4" == /mode/switch_sync && "$5" == std_msgs/msg/String ]]; then
    command /usr/bin/python3 -m factr_leader.sync_monitor "$@"
  else
    command ros2 "$@"
  fi
}
