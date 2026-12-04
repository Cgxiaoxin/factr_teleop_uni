#!/usr/bin/env bash
# Foreground SSH: source WBC env and run pnc bringup (thor or orin).
# Usage:
#   ./docs/script/start_thor_bringup.sh
#   ROBOT_PROFILE=orin ./docs/script/start_thor_bringup.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

factr_apply_profile

echo "== remote bringup profile=${ROBOT_PROFILE} via ${REMOTE_SSH} (body_ip=${ROBOT_BODY_IP} pnc=${PNC_SCRIPT_NAME}) =="
REMOTE_SCRIPT="$(factr_remote_bringup_inner)"
exec ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${REMOTE_SSH}" "bash -lc $(printf '%q' "${REMOTE_SCRIPT}")"
