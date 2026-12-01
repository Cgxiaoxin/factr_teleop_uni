# Task 4 Report: PC `gateway_client_node` MSG_TOPIC wiring

**Status:** Complete

## Delivered

- ZMQ `MSG_TOPIC` ids 1–3 → pub `/mode/switch_sync|teleop|stop` (RELIABLE depth 10 VOLATILE); `max_topic_age_ms` default 2000
- Sub `/teleop/state` (RELIABLE + TRANSIENT_LOCAL) → ZMQ id 4, side `"left"`
- Sub `/leader_arm/{left,right}/sync_progress` (RELIABLE + TRANSIENT_LOCAL) → ZMQ id 5 + matching side
- `dispatch_pc_inbound_mode_topic()` in `ros_map.py` + unit tests
- CMD/STATE/HB paths unchanged; `STATE_QOS` still BEST_EFFORT

## Commit

`feat(zmq): bridge mode and teleop state on PC gateway client`

## Tests

```bash
cd ros2_ws && PYTHONPATH=src/teleop_hitl/teleop_zmq_gateway:$PYTHONPATH \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/teleop_hitl/teleop_zmq_gateway/test -v
```

**23 passed**

## Concerns

- Outbound teleop/sync dropped when ZMQ link down (mirrors Thor mode drop); late joiners need latched QoS match on both ends
- Field: confirm `ros2 topic list | grep sync_progress` shows `/leader_arm/{side}/sync_progress` (no PC remap)

## Manual smoke (optional)

PC client + Thor server; arbiter mode switch should reach PC `/mode/*`; leader sync progress should appear on Thor.