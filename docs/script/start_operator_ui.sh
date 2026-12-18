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

if [[ ! -f "${FACTR_UI_CONFIG_DIR}/operator_ui.local.yaml" ]]; then
  echo "[warn] 未找到 ${FACTR_UI_CONFIG_DIR}/operator_ui.local.yaml：sudo 密码为空，时钟偏差无法自动修正。"
  echo "       先运行 ./docs/script/init_operator_ui_local.sh"
fi

echo "== factr_operator_ui ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} =="
echo "   Open http://127.0.0.1:8765"
echo ""

exec ros2 run factr_operator_ui operator_ui --ros-args \
  -p "repo_root:=${REPO_ROOT}"
