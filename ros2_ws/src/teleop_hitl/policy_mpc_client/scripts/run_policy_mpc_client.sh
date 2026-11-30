#!/usr/bin/env bash
# Thor HITL policy MPC client: ZMQ RTC + /control/trajectory (no second WBC).
# Requires pnc_gento_thor already running. Never invokes run_wbc_control.sh.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
pkg_dir="$(cd "${script_dir}/.." && pwd)"

ros_setup="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
camera_ros_setup="${CAMERA_ROS_SETUP:-}"
python_bin="${PYTHON_BIN:-python3}"

inference_endpoint="${INFERENCE_ENDPOINT:-tcp://192.168.201.253:5557}"
action_hz="${ACTION_HZ:-30}"
model_action_hz="${MODEL_ACTION_HZ:-30}"
observation_hz="${POLICY_OBSERVATION_HZ:-30}"
rtc_action_horizon="${RTC_ACTION_HORIZON:-50}"
rtc_max_prefix="${RTC_MAX_PREFIX:-10}"
skip_cameras="${SKIP_CAMERAS:-1}"
ensure_cameras_script="${ENSURE_CAMERAS_SCRIPT:-}"

if [[ -f "${ros_setup}" ]]; then
  set +u
  # shellcheck source=/dev/null
  source "${ros_setup}"
  set -u
else
  echo "[WARN] ROS_SETUP not found (${ros_setup}); assuming environment is pre-sourced" >&2
fi

if [[ -n "${camera_ros_setup}" && -f "${camera_ros_setup}" ]]; then
  set +u
  # shellcheck source=/dev/null
  source "${camera_ros_setup}"
  set -u
fi

# Prefer colcon install when present; else source tree for dev.
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  ws_install="$(cd "${pkg_dir}/../../.." 2>/dev/null && pwd)/install"
  if [[ -f "${ws_install}/setup.bash" ]]; then
  set +u
  # shellcheck source=/dev/null
  source "${ws_install}/setup.bash"
  set -u
  fi
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"

config_path="${POLICY_MPC_CONFIG:-${pkg_dir}/config/default.yaml}"

if [[ "${skip_cameras}" == "1" ]]; then
  echo "[INFO] SKIP_CAMERAS=1 (default): observations without images; start drivers separately for production"
else
  if [[ -n "${ensure_cameras_script}" && -x "${ensure_cameras_script}" ]]; then
    echo "[INFO] Ensuring cameras via ${ensure_cameras_script}"
    "${ensure_cameras_script}"
  else
    echo "[INFO] skip_cameras=0 but ENSURE_CAMERAS_SCRIPT unset; assuming camera topics are already publishing"
  fi
fi

client_args=(
  --config "${config_path}"
  --server "${inference_endpoint}"
  --action-hz "${action_hz}"
  --model-action-hz "${model_action_hz}"
  --observation-hz "${observation_hz}"
  --rtc-action-horizon "${rtc_action_horizon}"
  --rtc-max-prefix "${rtc_max_prefix}"
)

head_topic="${HEAD_COLOR_TOPIC:-/head_d435/camera/color/image_raw}"
left_wrist_topic="${WRIST_LEFT_TOPIC:-/left_wrist_d405/camera/color/image_raw}"
right_wrist_topic="${WRIST_RIGHT_TOPIC:-/right_wrist_d405/camera/color/image_raw}"

if [[ "${skip_cameras}" == "1" ]]; then
  client_args+=(--allow-missing-cameras)
else
  client_args+=(
    --ros-camera "head_color=${head_topic}"
    --ros-camera "wrist_left=${left_wrist_topic}"
    --ros-camera "wrist_right=${right_wrist_topic}"
  )
fi

if [[ -n "${TASK:-}" ]]; then
  client_args+=(--task "${TASK}")
fi
if [[ "${DRY_RUN:-0}" == "1" ]]; then
  client_args+=(--dry-run)
fi

echo "[INFO] Policy MPC client endpoint=${inference_endpoint} RTC=${rtc_max_prefix}/${rtc_action_horizon} action_hz=${action_hz}"
echo "[INFO] Gated on /skye/control_mode==AUTONOMOUS; native WBC is not started from this script"

exec "${python_bin}" -m policy_mpc_client.client_main "${client_args[@]}"