#!/usr/bin/env bash
# PC: FACTR leaders + ZMQ client for HITL (no local bridge).
#
# Usage:
#   ROBOT_PROFILE=thor SIDE=dual ./docs/script/start_dagger_local.sh
#   ROBOT_PROFILE=orin SIDE=right ./docs/script/start_dagger_local.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"
factr_source_local_ros || exit 1

factr_apply_profile
# ZMQ endpoint host = SSH host without user@
ZMQ_HOST="${REMOTE_SSH##*@}"
THOR_ZMQ="${THOR_ZMQ:-tcp://${ZMQ_HOST}:5600}"

export SIDE
if [[ -n "${TELEOP_REMOTE_SUDO_PASSWORD:-}" ]]; then
  export TELEOP_REMOTE_SUDO_PASSWORD
fi
# PC leaders use isolated Domain 20 (match factr_leader_zmq default).
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"

echo "== local dagger leaders SIDE=${SIDE} thor_zmq=${THOR_ZMQ} DOMAIN=${ROS_DOMAIN_ID} =="
exec ros2 launch teleop_bringup factr_leader_zmq.launch.py \
  "leader_device:=${LEADER_DEVICE}" \
  "side:=${SIDE}" \
  "remote_clock_host:=${REMOTE_SSH}" \
  "thor_zmq:=${THOR_ZMQ}"
