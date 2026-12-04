#!/usr/bin/env bash
# Shared env for FACTR teleop / Operator UI scripts.
# shellcheck shell=bash

_FACTR_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export REPO_ROOT="$(cd "${_FACTR_SCRIPT_DIR}/../../.." && pwd)"
export ROS2_WS="${ROS2_WS:-${REPO_ROOT}/ros2_ws}"

# Profile: thor | orin (default thor). Prefer `ROBOT_PROFILE=orin ./script.sh`
# (process env). Avoid `ROBOT_PROFILE=orin source env.sh` — bash temp-env drops it.
export ROBOT_PROFILE="${ROBOT_PROFILE:-thor}"

# Per-profile SSH / robot body IP (gento.yaml script override; not SSH host alone).
# Thor SSH historically user@6.6.7.101; body IP 6.6.7.191.
# Orin SSH nvidia@6.6.7.190; body IP 6.6.7.190.
factr_profile_defaults() {
  local p="${1:-${ROBOT_PROFILE}}"
  case "${p}" in
    orin)
      echo "nvidia@6.6.7.190|6.6.7.190|pnc_gento_orin"
      ;;
    thor|*)
      echo "user@6.6.7.101|6.6.7.191|pnc_gento_thor"
      ;;
  esac
}

factr_apply_profile() {
  # Refresh SSH / body IP / pnc script from ROBOT_PROFILE.
  # Explicit REMOTE_SSH / ROBOT_BODY_IP / PNC_SCRIPT_NAME win if already set
  # *and* FACTR_PROFILE_LOCK=1; otherwise profile defaults always apply.
  local prof rest
  prof="$(factr_profile_defaults "${ROBOT_PROFILE}")"
  if [[ "${FACTR_PROFILE_LOCK:-0}" != "1" ]]; then
    REMOTE_SSH="${prof%%|*}"
    rest="${prof#*|}"
    ROBOT_BODY_IP="${rest%%|*}"
    PNC_SCRIPT_NAME="${rest##*|}"
  else
    REMOTE_SSH="${REMOTE_SSH:-${prof%%|*}}"
    rest="${prof#*|}"
    ROBOT_BODY_IP="${ROBOT_BODY_IP:-${rest%%|*}}"
    PNC_SCRIPT_NAME="${PNC_SCRIPT_NAME:-${rest##*|}}"
  fi
  export REMOTE_SSH ROBOT_BODY_IP PNC_SCRIPT_NAME
  export THOR_SSH="${REMOTE_SSH}"
  export REMOTE_WBC="${REMOTE_WBC:-${THOR_WBC:-~/wbc_ws/x_wbc}}"
  export THOR_WBC="${REMOTE_WBC}"
  export REMOTE_VENV="${REMOTE_VENV:-${THOR_VENV:-~/venvs/x_wbc}}"
  export THOR_VENV="${REMOTE_VENV}"
  export REMOTE_ROS_DISTRO="${REMOTE_ROS_DISTRO:-${THOR_ROS_DISTRO:-}}"
  export THOR_ROS_DISTRO="${REMOTE_ROS_DISTRO}"
  export REMOTE_BRINGUP_CMD="${REMOTE_BRINGUP_CMD:-${THOR_BRINGUP_CMD:-}}"
  export THOR_BRINGUP_CMD="${REMOTE_BRINGUP_CMD}"
}
factr_apply_profile

# Local teleop / dagger leaders
export SIDE="${SIDE:-dual}"
export LEADER_DEVICE="${LEADER_DEVICE:-device_a}"
export CONNECT_ON_STARTUP="${CONNECT_ON_STARTUP:-true}"
export SYNC_DIAGNOSTICS="${SYNC_DIAGNOSTICS:-true}"
export ENABLE_GRIPPER="${ENABLE_GRIPPER:-true}"
export INFERENCE_ENDPOINT="${INFERENCE_ENDPOINT:-tcp://192.168.201.253:5557}"
export ROS_DOMAIN_ID_REMOTE="${ROS_DOMAIN_ID_REMOTE:-0}"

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

# Thor-only RS485 channel override (Orin keeps default both 485A — do not export).
factr_remote_rs485_exports() {
  local p="${1:-${ROBOT_PROFILE}}"
  if [[ "${p}" == "thor" ]]; then
    cat <<'EOF'
export RS485_L=485B
export RS485_R=485A
EOF
  fi
}

factr_remote_bringup_inner() {
  local profile wbc_q venv_q distro_hint bringup body_ip pnc_name rs485_block
  profile="${ROBOT_PROFILE}"
  wbc_q="${REMOTE_WBC}"
  venv_q="${REMOTE_VENV}"
  distro_hint="${REMOTE_ROS_DISTRO}"
  body_ip="${ROBOT_BODY_IP}"
  pnc_name="${PNC_SCRIPT_NAME}"
  if [[ -n "${REMOTE_BRINGUP_CMD}" ]]; then
    bringup="${REMOTE_BRINGUP_CMD}"
  else
    bringup="${wbc_q}/install/wbc_apps/share/wbc_apps/scripts/${pnc_name} bringup"
  fi
  rs485_block="$(factr_remote_rs485_exports "${profile}")"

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
  else echo '[remote] no jazzy/humble under /opt/ros' >&2; exit 1; fi
fi
source "/opt/ros/\${_distro}/setup.bash"
if [[ -f "\${_venv}/bin/activate" ]]; then
  source "\${_venv}/bin/activate"
fi
source "\${_wbc}/install/setup.bash"
set -u
export ROS_DOMAIN_ID='${ROS_DOMAIN_ID_REMOTE}'
# Body IP override for shared gento.yaml (do not rewrite yaml on disk).
export GENTO_ROBOT_IP='${body_ip}'
export ROBOT_IP='${body_ip}'
${rs485_block}
_bringup='${bringup}'
[[ "\${_bringup}" == ~* ]] && _bringup="\${HOME}\${_bringup:1}"
if [[ "\${_bringup}" == ~*/* ]]; then
  _b0="\${_bringup%% *}"
  _b1="\${_bringup#\${_b0}}"
  [[ "\${_b0}" == ~* ]] && _b0="\${HOME}\${_b0:1}"
  _bringup="\${_b0}\${_b1}"
fi
echo "[remote] profile=${profile} distro=\${_distro} ip=${body_ip} cwd=\$(pwd) bringup=\${_bringup}"
# shellcheck disable=SC2086
exec \${_bringup}
EOF
}

factr_remote_hitl_inner() {
  # Thor/Orin HITL stack. Cameras intentionally omitted (Orin path TBD).
  # Expect pnc already up. DOMAIN 0.
  local profile endpoint zmq_bind teleop_ws
  profile="${ROBOT_PROFILE}"
  endpoint="${INFERENCE_ENDPOINT}"
  zmq_bind="${ZMQ_BIND:-tcp://0.0.0.0:5600}"
  teleop_ws="${REMOTE_TELEOP_WS:-/data/ros2-teleop-gento/ros2_ws}"
  cat <<EOF
set -eo pipefail
export ROS_DOMAIN_ID='${ROS_DOMAIN_ID_REMOTE}'
export INFERENCE_ENDPOINT='${endpoint}'
_distro=
if [[ -f /opt/ros/jazzy/setup.bash ]]; then _distro=jazzy
elif [[ -f /opt/ros/humble/setup.bash ]]; then _distro=humble
else echo '[remote] no jazzy/humble' >&2; exit 1; fi
source "/opt/ros/\${_distro}/setup.bash"
if [[ -f /data/wbc/install/setup.bash ]]; then
  source /data/wbc/install/setup.bash
elif [[ -f "\${HOME}/wbc_ws/x_wbc/install/setup.bash" ]]; then
  source "\${HOME}/wbc_ws/x_wbc/install/setup.bash"
fi
_teleop='${teleop_ws}'
[[ "\${_teleop}" == ~* ]] && _teleop="\${HOME}\${_teleop:1}"
source "\${_teleop}/install/setup.bash"
echo "[remote] hitl profile=${profile} domain=\${ROS_DOMAIN_ID} endpoint=\${INFERENCE_ENDPOINT}"
exec ros2 launch hitl_dagger hitl_thor.launch.py \\
  inference_endpoint:=\${INFERENCE_ENDPOINT} \\
  zmq_bind:=${zmq_bind} \\
  robot_profile:=${profile}
EOF
}
