#!/usr/bin/env bash
# Foreground SSH: source WBC env on Thor and run pnc_gento_thor bringup.
# Operator UI treats this as a managed process; SIGTERM on ssh stops remote bringup.
#
# Usage:
#   ./docs/script/start_thor_bringup.sh
#   THOR_SSH=user@6.6.7.101 ./docs/script/start_thor_bringup.sh
#
# Requires SSH key auth (BatchMode).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

echo "== thor bringup via ${THOR_SSH} =="
REMOTE_SCRIPT="$(factr_remote_bringup_inner)"
exec ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
  "${THOR_SSH}" "bash -lc $(printf '%q' "${REMOTE_SCRIPT}")"
