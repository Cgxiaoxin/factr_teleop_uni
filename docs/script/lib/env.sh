#!/usr/bin/env bash
# Shared env for FACTR teleop quick-start / Operator UI scripts.
# shellcheck shell=bash

_FACTR_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# docs/script/lib -> repo root
export REPO_ROOT="$(cd "${_FACTR_SCRIPT_DIR}/../../.." && pwd)"
export ROS2_WS="${ROS2_WS:-${REPO_ROOT}/ros2_ws}"

# Thor remote bringup
export THOR_SSH="${THOR_SSH:-user@6.6.7.101}"
export THOR_WBC="${THOR_WBC:-~/wbc_ws/x_wbc}"
export THOR_VENV="${THOR_VENV:-~/venvs/x_wbc}"
export THOR_ROS_DISTRO="${THOR_ROS_DISTRO:-}"  # empty → probe jazzy then humble on remote
export THOR_BRINGUP_CMD="${THOR_BRINGUP_CMD:-}"  # empty → default pnc_gento_thor path

# Local teleop
export SIDE="${SIDE:-dual}"
export LEADER_DEVICE="${LEADER_DEVICE:-device_a}"
export CONNECT_ON_STARTUP="${CONNECT_ON_STARTUP:-true}"
export SYNC_DIAGNOSTICS="${SYNC_DIAGNOSTICS:-true}"
export ENABLE_GRIPPER="${ENABLE_GRIPPER:-true}"
# Clock sync sudo on Thor (launch may call sync_remote_clock). Leave unset if key-only.
# export TELEOP_REMOTE_SUDO_PASSWORD='...'

factr_detect_local_ros_distro() {
  if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    echo "${ROS_DISTRO}"
    return 0
  fi
  for d in humble jazzy iron; do
    if [[ -f "/opt/ros/${d}/setup.bash" ]]; then
      echo "${d}"
      return 0
    fi
  done
  return 1
}

factr_source_local_ros() {
  local distro
  distro="$(factr_detect_local_ros_distro)" || {
    echo "[factr] no /opt/ros/{humble,jazzy,iron}/setup.bash found" >&2
    return 1
  }
  # ROS setup.bash touches optional unset vars; nounset must be off while sourcing.
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/${distro}/setup.bash"
  if [[ -f "${ROS2_WS}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${ROS2_WS}/install/setup.bash"
  else
    echo "[factr] warning: ${ROS2_WS}/install/setup.bash missing; build ros2_ws first" >&2
  fi
  set -u
  return 0
}

factr_remote_bringup_inner() {
  # Printed into ssh remote bash -lc; uses THOR_* vars expanded locally.
  local wbc_q venv_q distro_hint
  wbc_q="${THOR_WBC}"
  venv_q="${THOR_VENV}"
  distro_hint="${THOR_ROS_DISTRO}"
  local bringup
  if [[ -n "${THOR_BRINGUP_CMD}" ]]; then
    bringup="${THOR_BRINGUP_CMD}"
  else
    bringup="${wbc_q}/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup"
  fi
  # Paths may use ~; expand on the remote (quoted ~ does not expand).
  # Do NOT use `set -u` before sourcing ROS setup.bash — it references
  # optional vars like AMENT_TRACE_SETUP_FILES and aborts under nounset.
  cat <<EOF
set -eo pipefail
_wbc='${wbc_q}'
_venv='${venv_q}'
[[ "\${_wbc}" == ~* ]] && _wbc="\${HOME}\${_wbc:1}"
[[ "\${_venv}" == ~* ]] && _venv="\${HOME}\${_venv:1}"
cd "\${_wbc}"
_distro='${distro_hint}'
if [[ -z "\${_distro}" ]]; then
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then _distro=jazzy
  elif [[ -f /opt/ros/humble/setup.bash ]]; then _distro=humble
  else echo '[thor] no jazzy/humble under /opt/ros' >&2; exit 1; fi
fi
# shellcheck disable=SC1090
source "/opt/ros/\${_distro}/setup.bash"
if [[ -f "\${_venv}/bin/activate" ]]; then
  # shellcheck disable=SC1090
  source "\${_venv}/bin/activate"
fi
# shellcheck disable=SC1090
source "\${_wbc}/install/setup.bash"
set -u
_bringup='${bringup}'
[[ "\${_bringup}" == ~* ]] && _bringup="\${HOME}\${_bringup:1}"
# Default bringup is "path bringup" — expand leading ~ on first token only.
if [[ "\${_bringup}" == ~*/* ]]; then
  _b0="\${_bringup%% *}"
  _b1="\${_bringup#\${_b0}}"
  [[ "\${_b0}" == ~* ]] && _b0="\${HOME}\${_b0:1}"
  _bringup="\${_b0}\${_b1}"
fi
echo "[thor] distro=\${_distro} cwd=\$(pwd) bringup=\${_bringup}"
# shellcheck disable=SC2086
exec \${_bringup}
EOF
}
