#!/usr/bin/env bash
# Ensure detached remote pnc bringup, call /control/recover, then tail logs.
# Closing this SSH (Ctrl+C / UI 结束会话) does NOT kill remote pnc.
#
# Usage:
#   ./docs/script/start_thor_bringup.sh
#   ROBOT_PROFILE=orin ./docs/script/start_thor_bringup.sh
#
# Kill remote pnc: ./docs/script/kill_remote_bringup.sh
# Kill+restart:    ./docs/script/restart_remote_bringup.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

factr_apply_profile

echo "== clock sync profile=${ROBOT_PROFILE} via ${REMOTE_SSH} =="
factr_sync_remote_clock

echo "== remote bringup profile=${ROBOT_PROFILE} via ${REMOTE_SSH} (body_ip=${ROBOT_BODY_IP} pnc=${PNC_SCRIPT_NAME}) =="
REMOTE_SCRIPT="$(factr_remote_bringup_inner 1)"
exec ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${REMOTE_SSH}" "bash -lc $(printf '%q' "${REMOTE_SCRIPT}")"
