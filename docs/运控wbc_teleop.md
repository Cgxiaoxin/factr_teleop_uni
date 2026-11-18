# 运控 WBC 真机遥操作启动步骤（Device A + Thor）

面向当前分支 `factr_teleop_gento`：**主臂 PC 上的 FACTR + `wbc_robot_bridge`，从臂由 Thor 上 WBC PNC 控制**。  
不启动进程内 Gento SDK。可选 HITL DAgger 不在本清单默认路径内。

更细的话题/架构见 [wbc_bridge.md](wbc_bridge.md)、[architecture.md](architecture.md)。联调勾选表见 [hw_smoke_checklist.md](hw_smoke_checklist.md)。  
双臂最短命令见 [运控wbc_teleop_dual.md](运控wbc_teleop_dual.md)。

## 拓扑

| 机器 | 角色 |
|---|---|
| 主臂 PC | `factr_leader` + `wbc_robot_bridge` |
| Thor（如 `6.6.7.101`） | WBC `/control` 常驻，控制从臂 |

两端同一 `ROS_DOMAIN_ID`（现场常用 `20`）。

## 0. 前置检查

**Thor**

- WBC PNC 已起来：`ros2 lifecycle get /control` 为 **active**
- 能看到 `/joint_states`、`/control/*` 等话题

**主臂 PC**

```bash
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc/install/setup.bash
source /data/coding/tianji/factr_teleop_uni/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=20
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

`factr_wbc` / `wbc_robot_bridge` 启动时默认 `sync_remote_clock:=true`，会 SSH 对齐 Thor，并打印 `[clock-sync] ...`。  
单独执行：

```bash
ros2 run teleop_bringup sync_remote_clock.py --host user@6.6.7.101
```

看到 `[clock-sync] OK` 即可。本机自测可加 `sync_remote_clock:=false`。

## 2. 启动遥操栈（终端 A，保持运行）

先选单臂或双臂（`SIDE` 与 launch 的 `side` 保持一致）：

| 模式 | `SIDE` / `side:=` | 起的主臂节点 |
|---|---|---|
| 右臂单臂 | `right` | `factr_leader_right` |
| 左臂单臂 | `left` | `factr_leader_left` |
| **双臂** | `dual` | 左右各一个 + 同一个 bridge |

```bash
export ROS_DOMAIN_ID=20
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

环境与 Domain 同终端 A，`SIDE` 与 launch 一致：

```bash
export ROS_DOMAIN_ID=20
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
- 夹爪：活动主臂夹爪后，可查 Thor/本机上 `/control/grippers/gripper_L/set_closed`、`gripper_R/set_closed` 是否成功

## 4. 双臂启动清单（从单右臂切过来）

1. 终端 B 发一次 `/mode/switch_stop`（若单臂还在遥操/同步中）
2. 终端 A Ctrl+C 结束单臂 `factr_wbc`
3. 终端 A：

```bash
export ROS_DOMAIN_ID=20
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
| topic list 只有 `/control/*`，没有 `/follower/*` | bridge 未起或 Domain 不一致 | 检查 Domain；先起 bridge/组合 launch |
| `缺少新鲜的大臂关节状态` | 文案有误，实为**从臂** stamp 过期/超前 | 看 `[clock-sync]`；对齐时钟；确认已重启使 `state_timeout=1.5` 生效 |
| `[clock-sync] ERROR` / sudo 要密码 | Thor 无免密 sudo | `export TELEOP_REMOTE_SUDO_PASSWORD=...` |
| chrony `Not synchronised` | Thor 出不了 NTP | 依赖启动时脚本手动拨表；或修好 NTP |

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
