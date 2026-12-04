#!/usr/bin/env bash
# Kill then ensure detached pnc bringup + /control/recover (one-shot, no log tail).
#
# Usage:
#   ./docs/script/restart_remote_bringup.sh
#   ROBOT_PROFILE=orin ./docs/script/restart_remote_bringup.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

factr_apply_profile

echo "== restart remote bringup profile=${ROBOT_PROFILE} via ${REMOTE_SSH} =="
KILL_SCRIPT="$(factr_remote_kill_bringup_inner)"
ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${REMOTE_SSH}" "bash -lc $(printf '%q' "${KILL_SCRIPT}")" || true

sleep 0.6

ENSURE_SCRIPT="$(factr_remote_bringup_inner 0)"
exec ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${REMOTE_SSH}" "bash -lc $(printf '%q' "${ENSURE_SCRIPT}")"
