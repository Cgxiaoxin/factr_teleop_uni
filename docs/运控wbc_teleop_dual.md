# 双臂遥操速查（Device A + Thor）

完整说明（环境、对时、单臂、故障）见 [运控wbc_teleop.md](运控wbc_teleop.md)。  
本文只保留**双臂**现场最短命令。

前置：已 `source` Humble、WBC install、本仓 `install/setup.bash`；Thor 上已用 C++ 运控 `pnc_gento_thor bringup`，且 `/control` 为 active。  
启动会**自动** `sync_remote_clock`；若 Thor sudo 要密码，必须先 `export TELEOP_REMOTE_SUDO_PASSWORD='...'`，否则对时失败 launch 仍会起、但 `switch_sync` 会因时钟差失败。

## 终端 A：启动（保持运行）

```bash
export SIDE=dual
export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 如需要

ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a \
  side:=dual \
  connect_on_startup:=true \
  sync_diagnostics:=true
```

确认：

- `[clock-sync] OK`
- `wbc_robot_bridge`: `WBC JOINT_DIRECT ready`
- `factr_leader_left` 与 `factr_leader_right` 均为 IDLE
- `/follower/left/joint_states`、`/follower/right/joint_states` 有数据

若刚跑完单臂，先 `/mode/switch_stop`，再 Ctrl+C 停掉单臂 launch，然后用上面命令重起。

## 终端 B：同步 → 遥操 → 停止

```bash
export SIDE=dual

ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
# 等 left + right 都 SYNCED

ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'

ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'

# 需要立刻停从臂时（检查返回）：
ros2 service call /follower/stop_motion std_srvs/srv/Trigger '{}'
```
