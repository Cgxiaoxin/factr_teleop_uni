# Task 4 Report: Client main loop + mode subscription

**Status:** Complete (unit-tested; Thor smoke manual)

**Branch:** `feat/hitl-policy-mpc-client`

## Delivered

| Area | Notes |
|------|-------|
| `client_main.py` | Wired RTC loop; `ControlModeListener` on `/skye/control_mode` (prefers `hitl_dagger/ControlMode.mode`, `std_msgs/String` fallback); QoS RELIABLE + TRANSIENT_LOCAL depth 1 |
| `client_loop.py` | `observation_request_allowed`, `accept_chunk`, `apply_next`, `consume_mode_edge` gate request/apply; buffer clear + optional `hold()` on leave AUTONOMOUS |
| `protocol.py`, `units.py`, `action_history.py`, `ros_cameras.py` | Ported helpers; cameras via Pillow JPEG |
| `config/default.yaml` | `tcp://192.168.201.253:5557`, RTC 10/50, `action_hz` 30 |
| `scripts/run_policy_mpc_client.sh` | Sources Thor ROS; **never** `run_wbc_control.sh`; `SKIP_CAMERAS` default **1** (`--allow-missing-cameras`) |
| `scripts/policy_mpc_client` | Thin wrapper |
| `launch/policy_mpc_client.launch.py` | `skip_cameras` default true |
| `setup.py` / `package.xml` | console_scripts + share install for config/launch |

## ModeGate behavior (vs wired)

1. Skip observation send when `not gate.requests_allowed()`.
2. Drop incoming chunks / skip pop+publish when `not gate.apply_allowed()`.
3. On `should_clear_buffer()`: `reset_phase`, full pending/history clear in main loop, optional `hold()`.
4. No WBC mode switch, no native control spawn.

## Tests

```bash
cd ros2_ws
PYTHONPATH=src/teleop_hitl/policy_mpc_client:$PYTHONPATH \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/teleop_hitl/policy_mpc_client/test -v
```

Expected: **16 passed**, 1 skipped (`test_trajectory_dict_to_msg_without_ros_init`).

## Manual Thor checklist

1. `pnc_gento_thor` + arbiter `AUTONOMOUS`.
2. `./scripts/run_policy_mpc_client.sh` or `ros2 launch policy_mpc_client policy_mpc_client.launch.py skip_cameras:=false` when cameras up.
3. `ros2 topic hz /control/trajectory` — nonzero in AUTONOMOUS only.
4. Switch to HUMAN → trajectory stops; client keeps ZMQ alive.

## Concerns

- Production needs `SKIP_CAMERAS=0` and external camera launch (`ENSURE_CAMERAS_SCRIPT` optional).
- `hitl_dagger` must be built on Thor for typed mode messages; fallback String works if arbiter publishes string JSON only (verify field format).
- Pillow required for real images (`python3-pil` in package.xml).

## Out of scope (Tasks 5–8)

Arbiter `switch_control_mode`, bridge `auto_switch_control_mode`, field docs.