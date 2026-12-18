#!/usr/bin/env bash
# Sequential CLI quick-start: remote pnc bringup (detached) → local factr_wbc.
# Sync / teleop remain manual (ros2 topic pub).
# Ctrl+C stops local teleop + SSH log tail; remote pnc stays (recover on next start).
# Kill remote pnc: ./docs/script/kill_remote_bringup.sh
#
# Usage:
#   ./docs/script/quick_start.sh
#   ROBOT_PROFILE=orin ./docs/script/quick_start.sh
# Remote sudo password (clock sync): ros2_ws/src/factr_operator_ui/config/operator_ui.local.yaml

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

THOR_PID=""
cleanup() {
  local code=$?
  if [[ -n "${THOR_PID}" ]] && kill -0 "${THOR_PID}" 2>/dev/null; then
    echo "[quick_start] stopping bringup log watcher (pid=${THOR_PID}); remote pnc kept"
    kill -TERM "${THOR_PID}" 2>/dev/null || true
    wait "${THOR_PID}" 2>/dev/null || true
  fi
  exit "${code}"
}
trap cleanup INT TERM EXIT

echo "[quick_start] ensuring remote bringup + /control/recover (profile=${ROBOT_PROFILE:-thor})..."
bash "${SCRIPT_DIR}/start_thor_bringup.sh" &
THOR_PID=$!

WAIT_S="${THOR_BRINGUP_WAIT_S:-15}"
echo "[quick_start] waiting ${WAIT_S}s for /joint_states (override THOR_BRINGUP_WAIT_S)..."
sleep "${WAIT_S}"

if ! kill -0 "${THOR_PID}" 2>/dev/null; then
  echo "[quick_start] bringup watcher exited early (recover/start failed?)" >&2
  wait "${THOR_PID}" || true
  exit 1
fi

echo "[quick_start] starting local teleop (foreground)..."
bash "${SCRIPT_DIR}/start_teleop_local.sh"
