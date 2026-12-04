# 运控 WBC 真机遥操作启动步骤（Device A + Thor）

面向当前分支 `factr_teleop_gento`：**主臂 PC 上的 FACTR + `wbc_robot_bridge`，从臂由 Thor 上 WBC PNC（C++ `control_node`）控制**。  
不启动进程内 Gento SDK。可选 HITL DAgger 不在本清单默认路径内；见 [Dagger/运控wbc_hitl.md](Dagger/运控wbc_hitl.md)（`hitl_enable:=true`）。

更细的架构见 [architecture.md](architecture.md)。  
双臂最短命令见 [运控wbc_teleop_dual.md](运控wbc_teleop_dual.md)。  
C++ 运控接口见 [C++/ros2_node.md](C++/ros2_node.md)。

## 拓扑

| 机器 | 角色 |
|---|---|
| 主臂 PC | `factr_leader` + `wbc_robot_bridge` |
| Thor（如 `6.6.7.101`） | WBC C++ `/control` 常驻，控制从臂 |

现场两端走默认 ROS Domain，**不必**再 `export ROS_DOMAIN_ID=...`。

## 0. 前置检查

**Thor**

```bash
# 典型入口（以本机实际 install 路径为准）
source /opt/ros/jazzy/setup.bash   # 或 humble
source ~/venvs/x_wbc/bin/activate  # 若环境需要
source ~/wbc_ws/x_wbc/install/setup.bash
~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup
```

- 确认 `/control` active：优先 `ros2 service call /control/get_state lifecycle_msgs/srv/GetState {}`（跨机 `ros2 lifecycle get` 可能 Node not found）
- 能看到 `/joint_states`、`/control/*` 等话题（详见 [C++/ros2_node.md](C++/ros2_node.md)）

**主臂 PC**

```bash
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc_python/install/setup.bash   # robot_msgs（外部仓，按本机实际路径）
# 本仓库 ros2_ws：在仓库根执行（repo 根 = docs 的上一级）
source ./ros2_ws/install/setup.bash
```

- 主臂串口在 `factr_leader/config/device_a/`（或 `device_b`）里已正确
- 能 SSH 到 Thor：`ssh user@6.6.7.101`（启动默认会对时）

若 Thor 的 `sudo` 需要密码，先导出（仅当前终端）：

```bash
export TELEOP_REMOTE_SUDO_PASSWORD='你的密码'
```

## 1. 跨机时钟（必做概念）

从臂 `/joint_states` 的 `header.stamp` 用的是 **Thor 系统时钟**；主臂用 **本机时钟** 算：

```text
age = PC_now - stamp
```

超过 `runtime.state_timeout`（当前 **1.5s**）会拒收从臂状态，`switch_sync` 失败。  
有线 ping 只有 ~1ms **不能**说明时钟已对齐——差的是墙钟，不是包延迟。

`factr_wbc` / `wbc_robot_bridge` **默认已开启** `sync_remote_clock:=true`（启动节点前自动 SSH 拨 Thor 表），日志前缀 `[clock-sync]`。  
注意：对时失败时 launch **仍会继续**（`--warn-only`）。若刷到 `ERROR` / 仍有约数秒 skew，或终端持续 `Rejected follower state ... age=+Ns`，说明自动对时没成功——通常要先 `export TELEOP_REMOTE_SUDO_PASSWORD=...`，或 Thor 上 chrony 把时间又拨回去。必须看到 `[clock-sync] OK` 再指望 `switch_sync` 成功。

单独重跑：

```bash
ros2 run teleop_bringup sync_remote_clock.py --host user@6.6.7.101
```

本机自测可加 `sync_remote_clock:=false`。

## 2. 启动遥操栈（终端 A，保持运行）

先选单臂或双臂（`SIDE` 与 launch 的 `side` 保持一致；**`SIDE` 环境变量不会被 launch 读取**）：

| 模式 | `SIDE` / `side:=` | 起的主臂节点 |
|---|---|---|
| 右臂单臂 | `right` | `factr_leader_right` |
| 左臂单臂 | `left` | `factr_leader_left` |
| **双臂** | `dual` | 左右各一个 + 同一个 bridge |

```bash
export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 如需要

# 单右臂：export SIDE=right
# 双臂：
export SIDE=dual

ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a \
  side:=$SIDE \
  connect_on_startup:=true \
  sync_diagnostics:=true
```

| 参数 | 说明 |
|---|---|
| `side:=left\|right\|dual` | 起哪侧主臂；**从臂始终由 WBC 管双臂**，bridge 仍会拆左右 `/follower/{side}/joint_states` |
| `connect_on_startup:=true` | bridge 自动切 WBC `JOINT_DIRECT` |
| `sync_remote_clock:=true` | 默认开启，启动前对时 |
| `enable_gripper:=false` | 可选手动关掉从臂夹爪服务（Robotiq/Modbus 异常时先只测臂） |

期望日志：

- `[clock-sync] OK: ...`
- `wbc_robot_bridge`: `WBC JOINT_DIRECT ready`
- 单臂：`factr_leader_right`（或 left）`IDLE：空闲，等待同步指令`
- **双臂**：同时出现 `factr_leader_left` 与 `factr_leader_right` 的 IDLE
- **不应**持续刷 `Rejected follower state ... stale`

快速确认从臂反馈：

```bash
ros2 topic echo /follower/left/joint_states --once
ros2 topic echo /follower/right/joint_states --once
```

若当前终端里还在跑**单臂** launch，先 Ctrl+C 停掉，再按上面用 `side:=dual` 重新启动。

## 3. 同步 → 遥操 → 停止（终端 B）

环境同终端 A（已 source），`SIDE` 与 launch 一致：

```bash
export SIDE=dual    # 单臂时改为 left 或 right
```

```bash
# 同步：主臂跟到从臂姿态并保持
ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
# 单臂：等到该侧 SYNCED
# 双臂：包装函数会等 left+right 都返回结果；两侧都 SYNCED 后退出码 0

ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'
# 小幅缓慢活动主臂，确认从臂跟随（双臂则左右分别确认）

# 停止主臂（双侧都会收到）
ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'

# 需要立刻停从臂时（检查服务返回）：
ros2 service call /follower/stop_motion std_srvs/srv/Trigger '{}'
```

说明：

- `source install/setup.bash` 后，对 `/mode/switch_sync` 的 `ros2 topic pub` 会附带同步反馈显示；Ctrl+C 只退出显示，不停臂
- `/mode/switch_*` 是广播话题；`SIDE` 只影响监视哪一侧反馈，**不会**只给单侧发 mode
- 双臂时一侧可能已 SYNCED、另一侧仍在 HOLD_SETTLING，以两侧都成功为准再 teleop
- 夹爪：活动主臂夹爪后，可查 `/control/grippers/gripper_L/set_closed`、`gripper_R/set_closed` 是否成功
- 同步前请确认**主臂**夹爪（FACTR ID8）在 YAML `limit_min/max` 内；越界会在 `sync_preflight` 被拒（与从臂 Robotiq 无关）

## 4. 双臂启动清单（从单右臂切过来）

1. 终端 B 发一次 `/mode/switch_stop`（若单臂还在遥操/同步中）
2. 终端 A Ctrl+C 结束单臂 `factr_wbc`
3. 终端 A：

```bash
export SIDE=dual
export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 如需要

ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a \
  side:=dual \
  connect_on_startup:=true \
  sync_diagnostics:=true
```

4. 确认日志里 **left + right** 都是 IDLE，且左右 `/follower/*/joint_states` 都有数据
5. 终端 B：`export SIDE=dual`，再按第 3 节 sync → teleop → stop

## 5. 常见故障

| 现象 | 原因 | 处理 |
|---|---|---|
| `Package 'wbc_robot_bridge' not found` | 未 source 本仓 install | `source .../factr_teleop_uni/ros2_ws/install/setup.bash` |
| topic list 只有 `/control/*`，没有 `/follower/*` | bridge 未起或 DDS 图未通 | 先起 `factr_wbc` / bridge；确认两端网络互通 |
| `缺少新鲜的大臂关节状态` / `Rejected follower state` | **从臂** stamp 过期/超前 | 看 `[clock-sync]`；对齐时钟 |
| `gripper(ID8) ... outside configured safe bounds` | **主臂** Dynamixel 夹爪越界 | 手动把主臂夹爪收到 YAML 限位内再 sync |
| `gripper ... set_closed rejected` / Modbus | **从臂** WBC 夹爪（如 Robotiq） | 先 `enable_gripper:=false` 只测臂；再查 Thor 夹爪驱动 |
| `Follower state expired; stopping` | 遥操中从臂反馈超时 | 查 `/follower/*/joint_states` 是否持续；DDS 拥堵/对时漂移 |
| `[clock-sync] ERROR` / sudo 要密码 | Thor 无免密 sudo | `export TELEOP_REMOTE_SUDO_PASSWORD=...` |
| chrony `Not synchronised` | Thor 出不了 NTP | 依赖启动时脚本手动拨表；或修好 NTP |
| `switch_control_mode` 失败 / Control is not active | `/control` 未 active | Thor 上确认 `pnc_gento_thor` 与 `get_state` |

## 6. 改配置后是否要重启？

| 改动 | 是否需要重启 launch |
|---|---|
| `state_timeout` / YAML | **要**（节点启动时加载） |
| 对时脚本 / launch 参数 | **要**重新 launch 才会再跑对时 |
| 仅时钟又漂了 | 可再跑 `sync_remote_clock.py`，或重启 launch |

## 相关文件

- 组合启动：`teleop_bringup/launch/factr_wbc.launch.py`
- 对时脚本：`teleop_bringup/scripts/sync_remote_clock.py`
- 主臂超时：`factr_leader/config/device_{a,b}/grav_comp_m6_{left,right}.yaml` → `runtime.state_timeout`
