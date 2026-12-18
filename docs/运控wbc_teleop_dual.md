# 双臂遥操速查（Thor + Thor）

完整说明（环境、对时、单臂、故障）见 [运控wbc_teleop.md](运控wbc_teleop.md)。  
本文只保留**双臂**现场最短命令。

**称呼：** 主臂 = 小臂（FACTR leader）；从臂 = 大臂（Thor / 机器人本体，`Joint*_L/R`）。

## 前置

- PC：已 `source` Humble、WBC install（`robot_msgs`）、本仓 `ros2_ws/install/setup.bash`
- Thor：`pnc_gento_thor bringup`，`/control` active，`/joint_states` 有数据
- 启动会**自动** `sync_remote_clock`；Thor sudo 要密码时先：

```bash
export TELEOP_REMOTE_SUDO_PASSWORD='...'
```

## 常用 launch 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `side:=dual` | `dual` | 起左右主臂；从臂始终由 WBC 管双臂 |
| `connect_on_startup:=true` | `false` | bridge **自动**切从臂 `JOINT_DIRECT` + `servoing_mode`；`false` 则启动后手切 |
| `servoing_mode` | `impedance` | 关节阻抗；切不上（如 SDK `-10`）时改 `position` 或手切 |
| `sync_diagnostics:=true` | `false` | 主臂发同步诊断；终端 B 才能看到详细 `[left]`/`[right]` 进度 |
| `enable_gripper:=true` | `true` | 从臂夹爪；Modbus/夹爪异常先 `false` 只测臂 |

## 快速启动脚本

Thor bringup + 本机 launch（**不含** sync/teleop）见 [`docs/script/quick_start.sh`](script/quick_start.sh)；浏览器会话见 [Operator_UI使用说明.md](Operator_UI使用说明.md)。

```bash
# 仓库根（sudo 密码填在 factr_operator_ui/config/operator_ui.local.yaml，见 Operator_UI使用说明.md）
./docs/script/quick_start.sh
# 或 UI：
./docs/script/start_operator_ui.sh
# pkill 运控基座（按机台选择 profile）
ROBOT_PROFILE=thor ./docs/script/kill_remote_bringup.sh
ROBOT_PROFILE=orin ./docs/script/kill_remote_bringup.sh
```

结束遥操 / Ctrl+C **默认不杀**远端运控基座（保留唯一 bringup，下次 `/control/recover`）。  
启动脚本会强制 singleton：发现多个 `robot_profile`/control 孤儿会先清再建一个，避免控制器被占死。  
要释放控制器（换机台 / 长时间离开 / FAULT）：

```bash
# 杀掉后台运控基座（Thor / Orin，按机台选择）
ROBOT_PROFILE=thor ./docs/script/kill_remote_bringup.sh
ROBOT_PROFILE=orin ./docs/script/kill_remote_bringup.sh
# 或杀完再拉起 + recover
ROBOT_PROFILE=thor ./docs/script/restart_remote_bringup.sh
ROBOT_PROFILE=orin ./docs/script/restart_remote_bringup.sh
# UI 顶栏：「重启运控基座」
```

## 终端 A：启动（保持运行）

### 关节 + 夹爪（现场默认）

```bash
export SIDE=dual
export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 如需要；推荐改填 operator_ui.local.yaml

ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=thor \
  side:=dual \
  connect_on_startup:=true \
  sync_diagnostics:=true \
  enable_gripper:=true
```

等价脚本：`./docs/script/start_teleop_local.sh`（Thor 基座需已起，或用 `start_thor_bringup.sh`）。

确认：

- `[clock-sync] OK`
- `wbc_robot_bridge`: `WBC JOINT_DIRECT ready (impedance)`（或你指定的 `servoing_mode`）
- `factr_leader_left` 与 `factr_leader_right` 均为 IDLE
- `/follower/left/joint_states`、`/follower/right/joint_states` 有频率

若刚跑完单臂：先 `/mode/switch_stop` → Ctrl+C 停单臂 launch → 用上面命令重起。

### 只测臂 / 夹爪异常

```bash
# 同上，改：
  enable_gripper:=false
```

### 不自动切模式（手切从臂）

```bash
ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=thor \
  side:=dual \
  connect_on_startup:=false \
  sync_diagnostics:=true \
  enable_gripper:=true
```

启动后在 **PC 或 Thor**（同一 ROS 图）手切：

```bash
# 关节阻抗（优先）
ros2 service call /control/switch_control_mode robot_msgs/srv/SwitchControlMode \
  "{control_mode: 1, servoing_mode: impedance, rt_group: 'AB'}"

# 阻抗失败时用位置
ros2 service call /control/switch_control_mode robot_msgs/srv/SwitchControlMode \
  "{control_mode: 1, servoing_mode: position, rt_group: 'AB'}"

# 确认
ros2 service call /control/get_control_cfg robot_msgs/srv/GetControlCfg
# 期望: control_mode=1, arm_servoing_modes 含 impedance 或 position
```

`control_mode: 1` = `JOINT_DIRECT`；`0` = `TRAJECTORY`。单臂切模式时不要同时填 `arm` 与 `rt_group`。

## 终端 B：同步 → 遥操 → 停止

```bash
export SIDE=dual   # 必须 dual，否则只显示一侧同步反馈

ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
# 等到 left 与 right 都出现 SYNCED，再发 teleop（缺一边则该侧从臂不会跟）

ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'
# launch 应同时有 [left]/[right] TELEOP：遥操中

# 夹爪：活动主臂夹爪，从臂应跟随开合（enable_gripper:=true 时）

ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'

# 立刻停从臂：
ros2 service call /follower/stop_motion std_srvs/srv/Trigger '{}'
```

同步前确认**主臂**夹爪（FACTR ID8）在 YAML `limit_min/max` 内，否则 `sync_preflight` 会拒。

## 双臂常见踩坑

| 现象 | 原因 | 处理 |
|---|---|---|
| `缺少新鲜的大臂关节状态` | 从臂 `/joint_states` 断 / Control FAULT | Thor recover 或重启 bringup；再确认 `/follower/*/joint_states` |
| 只有一侧 TELEOP、另一侧拒 teleop | 该侧主臂未 SYNCED | `SIDE=dual`，等 **左右都 SYNCED** 再 teleop |
| `switch_to_impedance failed: -10` | 从臂 SDK 拒阻抗 | recover 后改 `servoing_mode:=position` 或手切 position |
| 夹爪打崩 Control / Modbus | 从臂夹爪通道异常 | `enable_gripper:=false`；修好后再开夹爪 |
| `Follower state expired` | 遥操中从臂反馈超时 | 查 Control 是否 FAULT、DDS/对时 |
