#!/usr/bin/env bash
# Foreground SSH: hitl_thor.launch on remote (pnc must already be up).
# Cameras are NOT started (Orin/Thor leave to operator for now).
#
# Usage:
#   ROBOT_PROFILE=thor ./docs/script/start_remote_hitl.sh
#   ROBOT_PROFILE=orin INFERENCE_ENDPOINT=tcp://192.168.201.253:5557 ./docs/script/start_remote_hitl.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

factr_apply_profile

echo "== remote HITL profile=${ROBOT_PROFILE} via ${REMOTE_SSH} =="
echo "   INFERENCE_ENDPOINT=${INFERENCE_ENDPOINT} DOMAIN=${ROS_DOMAIN_ID_REMOTE}"
REMOTE_SCRIPT="$(factr_remote_hitl_inner)"
exec ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${REMOTE_SSH}" "bash -lc $(printf '%q' "${REMOTE_SCRIPT}")"
