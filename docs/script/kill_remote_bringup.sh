#!/usr/bin/env bash
# Kill detached pnc bringup on Thor/Orin (leaders / HITL untouched).
#
# Usage:
#   ./docs/script/kill_remote_bringup.sh
#   ROBOT_PROFILE=orin ./docs/script/kill_remote_bringup.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

factr_apply_profile

echo "== kill remote bringup profile=${ROBOT_PROFILE} via ${REMOTE_SSH} pnc=${PNC_SCRIPT_NAME} =="
REMOTE_SCRIPT="$(factr_remote_kill_bringup_inner)"
exec ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${REMOTE_SSH}" "bash -lc $(printf '%q' "${REMOTE_SCRIPT}")"
