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
# Orin SSH nvidia@6.6.7.100; body IP 6.6.7.190.
factr_profile_defaults() {
  local p="${1:-${ROBOT_PROFILE}}"
  case "${p}" in
    orin)
      echo "nvidia@6.6.7.100|6.6.7.190|pnc_gento_orin"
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
  factr_resolve_sudo_password "${ROBOT_PROFILE}"
}

# Remote sudo password (clock sync only). Single source: Operator UI config
# sudo_passwords.<profile> (default.yaml keeps it empty; put real values in the
# gitignored operator_ui.local.yaml). Never hardcode passwords in scripts/docs.
# Priority: TELEOP_REMOTE_SUDO_PASSWORD > <PROFILE>_SUDO_PASSWORD > local.yaml > default.yaml.
export FACTR_UI_CONFIG_DIR="${FACTR_UI_CONFIG_DIR:-${ROS2_WS}/src/factr_operator_ui/config}"
factr_resolve_sudo_password() {
  local p="${1:-${ROBOT_PROFILE}}" var val
  # Drop a value this function resolved for a different profile earlier.
  if [[ -n "${_FACTR_SUDO_RESOLVED_FOR:-}" && "${_FACTR_SUDO_RESOLVED_FOR}" != "${p}" ]]; then
    unset TELEOP_REMOTE_SUDO_PASSWORD _FACTR_SUDO_RESOLVED_FOR
  fi
  [[ -n "${TELEOP_REMOTE_SUDO_PASSWORD:-}" ]] && return 0
  var="$(printf '%s' "${p}" | tr '[:lower:]' '[:upper:]')_SUDO_PASSWORD"
  val="${!var:-}"
  if [[ -z "${val}" ]]; then
    val="$(python3 - "${p}" "${FACTR_UI_CONFIG_DIR}/operator_ui.local.yaml" \
      "${FACTR_UI_CONFIG_DIR}/default.yaml" 2>/dev/null <<'PY' || true
import sys
import yaml
for path in sys.argv[2:]:
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except OSError:
        continue
    val = (data.get("sudo_passwords") or {}).get(sys.argv[1])
    if val:
        print(val, end="")
        break
PY
)"
  fi
  if [[ -n "${val}" ]]; then
    export TELEOP_REMOTE_SUDO_PASSWORD="${val}"
    export _FACTR_SUDO_RESOLVED_FOR="${p}"
  fi
  return 0
}

# Best-effort wall-clock alignment with REMOTE_SSH; never fails the caller.
# Lines are prefixed [clock-sync] so the Operator UI step log keeps them.
factr_sync_remote_clock() {
  if [[ "${SYNC_REMOTE_CLOCK:-true}" != "true" ]]; then
    echo "[clock-sync] skipped (SYNC_REMOTE_CLOCK=${SYNC_REMOTE_CLOCK})"
    return 0
  fi
  python3 "${ROS2_WS}/src/teleop_bringup/scripts/sync_remote_clock.py" \
    --host "${REMOTE_SSH}" --label "${ROBOT_PROFILE}" \
    --max-skew "${REMOTE_CLOCK_MAX_SKEW:-0.15}" --check-sudo --warn-only || true
}
factr_apply_profile

# Local teleop / dagger leaders
export SIDE="${SIDE:-dual}"
export LEADER_DEVICE="${LEADER_DEVICE:-orin}"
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

# Resolve bringup argv string for current profile (tilde still expanded remotely).
factr_remote_bringup_cmd() {
  if [[ -n "${REMOTE_BRINGUP_CMD}" ]]; then
    echo "${REMOTE_BRINGUP_CMD}"
  else
    echo "${REMOTE_WBC}/install/wbc_apps/share/wbc_apps/scripts/${PNC_SCRIPT_NAME} bringup"
  fi
}

# Kill detached pnc bringup on remote (does not touch leaders / HITL).
# Real stack is python: wbc_apps.run.robot_profile … bringup + ros2 launch wbc.launch.
# Only signal PIDs whose /proc/pid/exe is python (never the kill bash itself).
factr_remote_kill_bringup_inner() {
  cat <<'EOF'
set -uo pipefail
echo "[remote] killing pnc/bringup (python robot_profile / wbc.launch)"

_is_python() {
  local exe
  exe="$(readlink -f "/proc/$1/exe" 2>/dev/null || true)"
  case "${exe}" in
    *python*) return 0 ;;
  esac
  return 1
}

_is_control_node() {
  local exe
  exe="$(readlink -f "/proc/$1/exe" 2>/dev/null || true)"
  case "${exe}" in
    */wbc_control/lib/wbc_control/control_node) return 0 ;;
  esac
  return 1
}

_cmd_of() {
  tr '\0' ' ' <"/proc/$1/cmdline" 2>/dev/null || true
}

# Patterns matched against python cmdlines only.
_PATS=(
  'wbc_apps.run.robot_profile'
  'wbc.launch.py'
  'wbc_apps/wbc_control_fault'
  'wbc_apps/wbc_planning'
)

_list_targets() {
  local pat pid cmd
  for pat in "${_PATS[@]}"; do
    for pid in $(pgrep -f -- "${pat}" 2>/dev/null || true); do
      _is_python "${pid}" || continue
      cmd="$(_cmd_of "${pid}")"
      printf '%s\t%s\n' "${pid}" "${cmd}"
    done
  done
  # C++ control_node holds the Gento SDK link; it is not a python process.
  for pid in $(pgrep -f -- 'wbc_control/lib/wbc_control/control_node' 2>/dev/null || true); do
    _is_control_node "${pid}" || continue
    cmd="$(_cmd_of "${pid}")"
    printf '%s\t%s\n' "${pid}" "${cmd}"
  done | sort -u -k1,1
}

_signal_targets() {
  local sig="$1"
  local pid cmd
  while IFS=$'\t' read -r pid cmd; do
    [[ -z "${pid}" ]] && continue
    echo "[remote] ${sig} pid=${pid} ${cmd}"
    kill "-${sig}" "${pid}" 2>/dev/null || true
  done
}

echo "[remote] before:"
_before="$(_list_targets)"
if [[ -z "${_before}" ]]; then
  echo "[remote]   (none)"
else
  printf '%s\n' "${_before}" | sed 's/^/[remote]   /'
fi

printf '%s\n' "${_before}" | _signal_targets TERM
# Detached runner scripts (bash), if any:
for pid in $(pgrep -f -- '/.cache/factr_teleop/pnc_bringup_.*\.run\.sh' 2>/dev/null || true); do
  echo "[remote] TERM runner pid=${pid}"
  kill -TERM "${pid}" 2>/dev/null || true
done
sleep 0.8

_still="$(_list_targets)"
if [[ -n "${_still}" ]]; then
  echo "[remote] still alive — KILL:"
  printf '%s\n' "${_still}" | sed 's/^/[remote]   /'
  printf '%s\n' "${_still}" | _signal_targets KILL
  sleep 0.3
fi

_after="$(_list_targets)"
echo "[remote] after:"
if [[ -n "${_after}" ]]; then
  printf '%s\n' "${_after}" | sed 's/^/[remote]   /' >&2
  echo "[remote] ERROR: bringup processes still present" >&2
  exit 1
fi
echo "[remote]   (none)"
echo "[remote] pnc bringup stopped"
EOF
}

# Ensure detached bringup + /control/recover. Mode:
#   attach=1 (default): tail log so local SSH watcher stays up; stop SSH ≠ kill pnc
#   attach=0: exit after recover (one-shot for restart API)
factr_remote_bringup_inner() {
  local profile wbc_q venv_q distro_hint bringup body_ip pnc_name rs485_block attach
  profile="${ROBOT_PROFILE}"
  wbc_q="${REMOTE_WBC}"
  venv_q="${REMOTE_VENV}"
  distro_hint="${REMOTE_ROS_DISTRO}"
  body_ip="${ROBOT_BODY_IP}"
  pnc_name="${PNC_SCRIPT_NAME}"
  bringup="$(factr_remote_bringup_cmd)"
  rs485_block="$(factr_remote_rs485_exports "${profile}")"
  attach="${1:-1}"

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
_cache="\${HOME}/.cache/factr_teleop"
_log="\${_cache}/pnc_bringup_${profile}.log"
_runner="\${_cache}/pnc_bringup_${profile}.run.sh"
mkdir -p "\${_cache}"
echo "[remote] profile=${profile} distro=\${_distro} ip=${body_ip} cwd=\$(pwd) bringup=\${_bringup} log=\${_log}"

_control_ready() {
  ros2 service list 2>/dev/null | grep -q '/control/recover' \\
    || ros2 service list 2>/dev/null | grep -q '/control/switch_control_mode'
}

# Only count real python workloads (ignore this SSH bash cmdline).
_is_python() {
  local exe
  exe="\$(readlink -f "/proc/\$1/exe" 2>/dev/null || true)"
  case "\${exe}" in
    *python*) return 0 ;;
  esac
  return 1
}

_is_control_node() {
  local exe
  exe="\$(readlink -f "/proc/\$1/exe" 2>/dev/null || true)"
  case "\${exe}" in
    */wbc_control/lib/wbc_control/control_node) return 0 ;;
  esac
  return 1
}

_profile_pids() {
  local pid
  for pid in \$(pgrep -f -- 'wbc_apps.run.robot_profile' 2>/dev/null || true); do
    _is_python "\${pid}" || continue
    echo "\${pid}"
  done
}

_kill_python_stack() {
  local pat pid cmd
  for pat in \\
    'wbc_apps.run.robot_profile' \\
    'wbc.launch.py' \\
    'wbc_apps/wbc_control_fault' \\
    'wbc_apps/wbc_planning'
  do
    for pid in \$(pgrep -f -- "\${pat}" 2>/dev/null || true); do
      _is_python "\${pid}" || continue
      cmd="\$(tr '\\0' ' ' <"/proc/\${pid}/cmdline" 2>/dev/null || true)"
      echo "[remote] KILL orphan pid=\${pid} \${cmd}"
      kill -TERM "\${pid}" 2>/dev/null || true
    done
  done
  for pid in \$(pgrep -f -- 'wbc_control/lib/wbc_control/control_node' 2>/dev/null || true); do
    _is_control_node "\${pid}" || continue
    cmd="\$(tr '\\0' ' ' <"/proc/\${pid}/cmdline" 2>/dev/null || true)"
    echo "[remote] KILL orphan pid=\${pid} \${cmd}"
    kill -TERM "\${pid}" 2>/dev/null || true
  done
  sleep 0.5
  for pat in \\
    'wbc_apps.run.robot_profile' \\
    'wbc.launch.py' \\
    'wbc_apps/wbc_control_fault' \\
    'wbc_apps/wbc_planning'
  do
    for pid in \$(pgrep -f -- "\${pat}" 2>/dev/null || true); do
      _is_python "\${pid}" || continue
      kill -KILL "\${pid}" 2>/dev/null || true
    done
  done
  for pid in \$(pgrep -f -- 'wbc_control/lib/wbc_control/control_node' 2>/dev/null || true); do
    _is_control_node "\${pid}" || continue
    kill -KILL "\${pid}" 2>/dev/null || true
  done
  sleep 0.3
}

_start_detached_bringup() {
  echo "[remote] starting detached pnc bringup (nohup, singleton)"
  cat >"\${_runner}" <<RUN
#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID='${ROS_DOMAIN_ID_REMOTE}'
export GENTO_ROBOT_IP='${body_ip}'
export ROBOT_IP='${body_ip}'
${rs485_block}
source "/opt/ros/\${_distro}/setup.bash"
if [[ -f "\${_venv}/bin/activate" ]]; then
  source "\${_venv}/bin/activate"
fi
source "\${_wbc}/install/setup.bash"
cd "\${_wbc}"
# shellcheck disable=SC2086
exec \${_bringup}
RUN
  chmod +x "\${_runner}"
  nohup "\${_runner}" >>"\${_log}" 2>&1 < /dev/null &
  echo "[remote] pnc nohup pid=\$! runner=\${_runner}"
}

_pids="\$(_profile_pids)"
_n=0
[[ -n "\${_pids}" ]] && _n="\$(printf '%s\n' "\${_pids}" | grep -c . || true)"
echo "[remote] robot_profile python count=\${_n}"
if [[ "\${_n}" -gt 1 ]]; then
  echo "[remote] WARN: multiple bringup stacks on body ${body_ip} — enforce singleton (kill all, start one)" >&2
  printf '%s\n' "\${_pids}" | sed 's/^/[remote]   pid=/' >&2
  _kill_python_stack
  _start_detached_bringup
elif [[ "\${_n}" -eq 1 ]]; then
  echo "[remote] singleton bringup ok (pid=\${_pids}) — skip relaunch, recover only"
else
  if _control_ready; then
    echo "[remote] WARN: /control in DDS but no robot_profile process (stale?) — starting fresh singleton" >&2
  fi
  _start_detached_bringup
fi

_deadline=\$((SECONDS + 90))
while ! _control_ready; do
  if (( SECONDS >= _deadline )); then
    echo "[remote] ERROR: /control services not ready within 90s; last log:" >&2
    tail -n 40 "\${_log}" >&2 || true
    exit 1
  fi
  sleep 0.5
done

echo "[remote] calling /control/recover (std_srvs/Trigger)"
set +e
_recover_out="\$(ros2 service call /control/recover std_srvs/srv/Trigger {} 2>&1)"
_recover_rc=\$?
set -e
printf '%s\n' "\${_recover_out}"
if [[ "\${_recover_rc}" -ne 0 ]]; then
  echo "[remote] ERROR: /control/recover failed rc=\${_recover_rc}" >&2
  exit "\${_recover_rc}"
fi
if printf '%s\n' "\${_recover_out}" | grep -Eqi 'success[=:]? *False'; then
  echo "[remote] ERROR: /control/recover returned success=False" >&2
  exit 1
fi
echo "[remote] recover ok"

if [[ '${attach}' == '1' ]]; then
  echo "[remote] attaching log tail (session stop closes SSH only; pnc stays)"
  touch "\${_log}"
  exec tail -n 20 -F "\${_log}"
fi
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
