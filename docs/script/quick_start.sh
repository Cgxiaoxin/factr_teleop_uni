#!/usr/bin/env bash
# Sequential CLI quick-start: Thor bringup (background) → local factr_wbc.
# Sync / teleop remain manual (ros2 topic pub). Ctrl+C stops both.
#
# Usage:
#   ./docs/script/quick_start.sh
#   TELEOP_REMOTE_SUDO_PASSWORD='1' ./docs/script/quick_start.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/env.sh"

THOR_PID=""
cleanup() {
  local code=$?
  if [[ -n "${THOR_PID}" ]] && kill -0 "${THOR_PID}" 2>/dev/null; then
    echo "[quick_start] stopping thor bringup (pid=${THOR_PID})"
    kill -TERM "${THOR_PID}" 2>/dev/null || true
    wait "${THOR_PID}" 2>/dev/null || true
  fi
  exit "${code}"
}
trap cleanup INT TERM EXIT

echo "[quick_start] starting remote bringup (profile=${ROBOT_PROFILE:-thor}) in background..."
bash "${SCRIPT_DIR}/start_thor_bringup.sh" &
THOR_PID=$!

WAIT_S="${THOR_BRINGUP_WAIT_S:-15}"
echo "[quick_start] waiting ${WAIT_S}s for Thor /joint_states (override THOR_BRINGUP_WAIT_S)..."
sleep "${WAIT_S}"

if ! kill -0 "${THOR_PID}" 2>/dev/null; then
  echo "[quick_start] thor bringup exited early" >&2
  wait "${THOR_PID}" || true
  exit 1
fi

echo "[quick_start] starting local teleop (foreground)..."
# Replace this shell with local launch; trap still runs on signal via EXIT after kill.
bash "${SCRIPT_DIR}/start_teleop_local.sh"
