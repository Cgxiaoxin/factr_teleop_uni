# FACTR ↔ WBC Bridge

分支 `factr_teleop_gento`：用 `wbc_robot_bridge` 对接运控基座（WBC）`/control`。本分支已移除进程内 `skye_robot_driver` / Gento SDK；控制器由 Thor 上 WBC PNC 独占。

## 部署 A

| 机器 | 进程 |
|---|---|
| 主臂 PC | `factr_leader` + `wbc_robot_bridge`（+ 可选 HITL arbiter） |
| Thor | WBC PNC（`/control`、`/planning`）常驻 |

两端相同 `ROS_DOMAIN_ID`；本机调试可 `ROS_LOCALHOST_ONLY=1`。构建前需能 source 到 WBC 的 `robot_msgs`：

```bash
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc/install/setup.bash   # 或 Thor 上的 WBC install
cd ros2_ws && colcon build --symlink-install --packages-up-to teleop_bringup
source install/setup.bash
```

启动示例：

```bash
ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a \
  side:=dual \
  connect_on_startup:=true \
  servoing_mode:=position
```

`connect_on_startup=true` 时 bridge 会调用 `/control/switch_control_mode` 进入 `JOINT_DIRECT`。WBC Control 必须已为 **active**。

## 跨机时钟（必读）

WBC 在 Thor 上给 `/joint_states` 打的是 **Thor 系统时钟**；`wbc_robot_bridge` 原样转发；`factr_leader` 用 **主臂 PC 时钟** 算：

```text
age = PC_now - msg.header.stamp
```

`age` 超过 `runtime.state_timeout`（当前 device 配置 **1.5s**）会拒收从臂状态，`switch_sync` 失败。  
这与有线 ping（~1ms）不是一回事：网络延迟很低时，**墙钟差 0.5~2s 仍会让每一帧都“过期”**。

启动 `factr_wbc` / `wbc_robot_bridge` 时默认 `sync_remote_clock:=true`，会 SSH 到 `remote_clock_host`（默认 `user@6.6.7.101`）对齐远端时间，并在终端打印 `[clock-sync] ...`。手动执行：

```bash
export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 若远端 sudo 需要密码
ros2 run teleop_bringup sync_remote_clock.py --host user@6.6.7.101
```

无 SSH / 本机自测可 `sync_remote_clock:=false`。

## 话题与服务对照

### Bridge 对外（遥操 / 未来 arbiter）

| 接口 | 类型 | 语义 |
|---|---|---|
| `/leader/{side}/command` | JointState | 相对/遥操入口：主臂逻辑关节 → 映射 → WBC |
| `/follower/{side}/command_absolute` | JointState | 绝对入口（Path B）：从臂绝对关节，**不再映射**；bridge 对最新点 125 Hz ZOH 重发 |
| `/follower/policy_action_chunk` | `hitl_dagger/PolicyActionChunk` | 绝对入口（Path A）：整段 chunk；`interpolate_action_chunk:=true` 时按 `t0+dt` 线性插值后 125 Hz 下发 |
| `/leader/{side}/gripper_command` | JointState | 归一化开合；bridge 转 WBC 夹爪服务 |
| `/follower/{side}/joint_states` | JointState | `l_j1..l_j7` / `r_j1..r_j7`，供主臂同步 |
| `/follower/{side}/action_applied` | JointState | 最近一次实际下发的从臂绝对目标 |
| `/follower/hold_current` | Trigger | → `/control/hold` |
| `/follower/stop_motion` | Trigger | → `/control/hold`（退出跟随并保持） |
| `/follower/emergency_stop` | Trigger | → `/control/hold`（同 stop；急停语义由 WBC/硬件保证） |

### Bridge → WBC

| 接口 | 说明 |
|---|---|
| `/control/switch_control_mode` | `JOINT_DIRECT` + `servoing_mode` + `rt_group=AB` |
| `/control/joint_command` | `robot_msgs/JointCommand`，BEST_EFFORT depth 1 |
| `/joint_states` | 反馈源；拆成左右 follower 话题 |
| `/control/grippers/gripper_{L,R}/set_closed` | `SetBool`：true=闭 |
| `/control/hold` | 停跟随保持 |

### 关节名

| Teleop | WBC Gento |
|---|---|
| `l_j1`…`l_j7` | `Joint1_L`…`Joint7_L` |
| `r_j1`…`r_j7` | `Joint1_R`…`Joint7_R` |
| 夹爪开度 [0,1]（1=开） | `gripper_L` / `gripper_R`；服务用闭=true |

### 与旧 `/gento` 对照（Dagger 迁入用）

| 旧 Skye HITL | 本仓 |
|---|---|
| `/gento/{side}_joint_control` | `/leader/{side}/command` |
| `/gento/{side}_joint_control_abs` | `/follower/{side}/command_absolute` |
| `/gento/joint_states` 分侧 | `/follower/{side}/joint_states` |
| `/gento/hold_current` | `/follower/hold_current` |
| `/skye/policy_action` 等 | Phase 2 保留；仍由 arbiter 消费 |

**硬约束**：任意时刻只有 bridge 写入 `/control/joint_command`。Phase 2 时 arbiter 是 bridge 的唯一上游；leader 与 policy 不得直连 WBC。

## 映射

- 相对模式：首帧用当前从臂反馈种参考；`follower = ref + sign * unwrap(leader - leader_ref)`（与原 C++ 相对公式一致）。限位钳位与每周期 `max_delta` 在 bridge 内。
- 绝对模式：`teleop_mapping.JointMapping.forward`（pairing 中的 order/signs/offsets）。
- 同步：主臂仍用 pairing 里 `sync_joint_*` 的 Python 逆映射（恒等同步保持 Device A 旧流程）。

## Git

- 开发分支：`factr_teleop_gento`；push：`git push -u origin factr_teleop_gento`。
- `main` 继续跟踪 `http://192.168.201.253:8929/yyliu/factr_teleop_uni.git`，不把本分支专改默认合入 `main`。
- 拆独立仓：新建 GitLab 空仓 → `git remote add gento-origin <url>` → 将本分支推为新仓 `main`；本仓 `origin`/`main` 不变。

## HITL DAgger

包 `hitl_dagger` 已从 Skye 仓迁入并完成话题重命名；联调步骤见 [design/dagger_port.md](design/dagger_port.md)。
真机联调清单见 [hw_smoke_checklist.md](hw_smoke_checklist.md)。

## SDK driver

本分支不再包含 `skye_robot_driver` 与 `third_party/gento_sdk`。需要旧直连路径时，使用 `Skye_ROS_Bridge` 或本仓 git 历史。
