#!/usr/bin/env bash
# Local PC: FACTR leaders + wbc_robot_bridge (factr_wbc.launch).
# Does NOT publish switch_sync / switch_teleop.
#
# Usage (repo root or any cwd):
#   ./docs/script/start_teleop_local.sh
#   SIDE=dual TELEOP_REMOTE_SUDO_PASSWORD='...' ./docs/script/start_teleop_local.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"
factr_source_local_ros || exit 1

export SIDE
if [[ -n "${TELEOP_REMOTE_SUDO_PASSWORD:-}" ]]; then
  export TELEOP_REMOTE_SUDO_PASSWORD
fi

echo "== local teleop SIDE=${SIDE} leader_device=${LEADER_DEVICE} =="
echo "   connect_on_startup=${CONNECT_ON_STARTUP} sync_diagnostics=${SYNC_DIAGNOSTICS} enable_gripper=${ENABLE_GRIPPER}"

exec ros2 launch teleop_bringup factr_wbc.launch.py \
  "leader_device:=${LEADER_DEVICE}" \
  "side:=${SIDE}" \
  "remote_clock_host:=${REMOTE_SSH}" \
  "connect_on_startup:=${CONNECT_ON_STARTUP}" \
  "sync_diagnostics:=${SYNC_DIAGNOSTICS}" \
  "enable_gripper:=${ENABLE_GRIPPER}"
