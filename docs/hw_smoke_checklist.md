# Device A + Thor WBC 联调清单（部署 A）

前置：Thor 上 WBC PNC 已 active；主臂 PC 已 source ROS Humble、WBC `robot_msgs` install、本仓 `install/setup.bash`；两端相同 `ROS_DOMAIN_ID`。  
跨机时启动会默认做 `sync_remote_clock`（见 [wbc_bridge.md](wbc_bridge.md)）；若 sudo 要密码，先 `export TELEOP_REMOTE_SUDO_PASSWORD=...`。

## 0. 无硬件冒烟（本机）

```bash
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc/install/setup.bash
cd ros2_ws && source install/setup.bash
ros2 launch teleop_bringup factr_wbc.launch.py --show-args
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=189 colcon test --packages-select wbc_robot_bridge teleop_bringup teleop_mapping --event-handlers console_direct+
```

## 1. Bridge ↔ WBC（可无主臂）

Thor：确认 `ros2 lifecycle get /control` 为 active。

主臂 PC：

```bash
ros2 launch wbc_robot_bridge wbc_robot_bridge.launch.py connect_on_startup:=true
ros2 topic echo /follower/left/joint_states --once
# 绝对入口冒烟
ros2 topic pub --once /follower/left/command_absolute sensor_msgs/msg/JointState \
  "{name: [l_j1,l_j2,l_j3,l_j4,l_j5,l_j6,l_j7], position: [0,0,0,0,0,0,0]}"
ros2 topic echo /control/joint_command --once
ros2 service call /follower/hold_current std_srvs/srv/Trigger {}
```

## 2. 单臂同步与遥操

```bash
export SIDE=left
ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a side:=$SIDE connect_on_startup:=true sync_diagnostics:=true
ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
# SYNCED 后
ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'
ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'
```

## 3. 双臂与夹爪

`side:=dual`；活动夹爪后检查 `/control/grippers/gripper_L/set_closed` 调用是否成功。

## 记录

| 项 | 结果 | 日期 |
|---|---|---|
| show-args / 离线测试 |  |  |
| bridge joint_states |  |  |
| absolute → JointCommand |  |  |
| hold |  |  |
| 单臂 sync/teleop |  |  |
| 双臂 |  |  |

## 本机执行记录（2026-11-17）

| 项 | 结果 |
|---|---|
| show-args / 离线测试 | 通过（86 pytest，含 bridge JointCommand 冒烟） |
| Thor WBC `/control` active | 本机未运行；待现场 |
| 单臂/双臂真机 sync/teleop | 待现场（见上文步骤 2–3） |
