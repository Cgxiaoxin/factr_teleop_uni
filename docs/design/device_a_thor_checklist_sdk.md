# Device A＋Thor 操作清单（SDK 遗留）

> **归档说明**：本清单针对已从此分支移除的 `factr_skye` / `skye_robot_driver` 路径。  
> 当前请使用 [../hw_smoke_checklist.md](../hw_smoke_checklist.md)（WBC）。保留本文仅供对照历史步骤。

按四阶段执行；每阶段通过后再继续，异常时使用文末停止命令。左右单臂分别验收，最后验收双臂。

## 准备

```bash
cd ~/projects/factr_teleop_uni/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export SIDE=left  # 验收右侧时，两个终端均改为 right
export ROBOT_IP='6.6.7.191'  #填写实际IPv4地址
```

```bash
# 左侧 FTBEO9L1，右侧 FTBEO8WL；通过设备 ID 查找串口，避免 ttyUSB 编号变化。
for SERIAL in FTBEO9L1 FTBEO8WL; do
  PORT="/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_${SERIAL}-if00-port0"
  TTY=$(basename "$(readlink -f "$PORT")")
  echo 1 | sudo tee "/sys/class/tty/$TTY/device/latency_timer"
  cat "/sys/class/tty/$TTY/device/latency_timer"  # 应输出 1
done
```

## 1. 无大臂回零与保持

终端 A：仅启动主臂。

```bash
ros2 launch factr_leader "start_teleop_m6_${SIDE}.launch.py" \
  leader_device:=device_a \
  sync_diagnostics:=true
```

终端 B：将七个臂关节回到逻辑零位（0 rad）并保持；夹爪使用配置中的保持目标。该工具发送 `joint_move`，不依赖从臂反馈。

```bash
export LEADER_CONFIG="$(ros2 pkg prefix --share factr_leader)/config/device_a/grav_comp_m6_${SIDE}.yaml"

ros2 run factr_leader factr_sync_trial move \
  --side "$SIDE" --config "$LEADER_CONFIG" \
  --target 0 0 0 0 0 0 0 --execute
```

观察终端 B 的同步反馈 `SYNCED`，继续观察保持。

**停止主臂**：先托住主臂，停止会关闭主臂力矩。

```bash
ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'
```

## 2. 有大臂同步保持并切遥操

### 终端 A

退出阶段 1 的 launch，启动单侧组合。

```bash
ros2 launch teleop_bringup factr_skye.launch.py \
  leader_device:=device_a \
  follower_profile:=thor \
  side:="$SIDE" \
  robot_ip:="$ROBOT_IP" \
  connect_on_startup:=true \
  sync_diagnostics:=true
```

### 终端 B

确认从臂连接成功、姿态适合主臂同步后发送：

```bash
ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
```

观察终端 B 的同步反馈：`TELEOP_SYNCING → HOLD_SETTLING → SYNCED`，同时查看达标轴数、位置/速度误差及连续稳定时间。Ctrl+C 仅退出显示，停止请发送 `/mode/switch_stop`。

确认该侧 `SYNCED`。

```bash
ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'
```

确认日志进入 `TELEOP`；先小幅逐关节移动主臂，再缓慢开合主臂夹爪。

**停止主臂**：先托住主臂，停止会关闭主臂力矩。

```bash
ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'
```

## 4. 双臂验收

### 终端 A

停止并退出单侧 launch，再启动双侧。

```bash
ros2 launch teleop_bringup factr_skye.launch.py \
  leader_device:=device_a \
  follower_profile:=thor \
  side:=dual \
  robot_ip:="$ROBOT_IP" \
  connect_on_startup:=true \
  sync_diagnostics:=true
```

### 终端 B

切换为双侧反馈，再同步。

```bash
export SIDE=dual
ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
```

分别确认终端 B 中 **`[left] SYNCED` 和 `[right] SYNCED`**，两侧保持稳定后再执行：

```bash
ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'
```

小幅同时操作双臂和双夹爪，再执行停止、恢复、重新同步与接管。

```bash
ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'
```
