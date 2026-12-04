#!/usr/bin/env bash
# Host FACTR Operator UI (FastAPI + Svelte). Browser: http://127.0.0.1:8765
#
# Usage (repo root):
#   ./docs/script/start_operator_ui.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"
factr_source_local_ros || exit 1

echo "== factr_operator_ui ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} =="
echo "   Open http://127.0.0.1:8765"
echo ""

exec ros2 run factr_operator_ui operator_ui --ros-args \
  -p "repo_root:=${REPO_ROOT}"
