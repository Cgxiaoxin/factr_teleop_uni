# WBC 运控基座 ROS 2 接口清单

基于 `pnc_gento_thor bringup` 实机运行快照整理（`/control`、`/planning` 均为 `active`）。

更细的字段与调用示例见：`src/wbc/robot_msgs/README.md`。

---

## 0. 节点一览

| 节点 | 进程 | 职责 |
|---|---|---|
| `/control` | `control_node`（C++） | 运控核心：模式、流式命令、Action、状态发布、设备操作 |
| `/planning` | Python | 规划：PlanningAction → 下发 ControlAction |
| `/control_fault_monitor` | Python | 订阅 `/control/fault`，辅助故障监控 |

非 WBC（底盘 / 驱动 / SLAM / 导航等）节点不在本文范围，例如 `/driver_*`、`/move/*`、`/slam/*`、`/server/*`、`/navigation/*`。

---

## 1. Topic

### 1.1 命令输入（订阅 → `/control`）

| Topic | 类型 | 方向 | 用途 |
|---|---|---|---|
| `/control/joint_command` | `robot_msgs/msg/JointCommand` | 外部 → Control | 关节流式遥操（需 `JOINT_DIRECT`） |
| `/control/trajectory` | `robot_msgs/msg/Trajectory` | 外部 → Control | 轨迹 / 末端流（需 `TRAJECTORY`） |

### 1.2 状态与反馈（`/control` 发布）

| Topic | 类型 | 用途 |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 实际关节位置 / 速度 / 力矩，夹爪开度 |
| `/joint_command` | `sensor_msgs/msg/JointState` | 已下发的关节与夹爪目标 |
| `/joint_external_effort` | `sensor_msgs/msg/JointState` | 关节外力矩估计（`name`/`effort`） |
| `/ee_states/tcp_L/pose` | `geometry_msgs/msg/PoseStamped` | 左 TCP 实际位姿 |
| `/ee_states/tcp_R/pose` | `geometry_msgs/msg/PoseStamped` | 右 TCP 实际位姿 |
| `/ee_states/tcp_L/wrench` | `geometry_msgs/msg/WrenchStamped` | 左 TCP 力/力矩（设备能力相关，预留/可选） |
| `/ee_states/tcp_R/wrench` | `geometry_msgs/msg/WrenchStamped` | 右 TCP 力/力矩（设备能力相关，预留/可选） |
| `/ee_commands/tcp_L/pose` | `geometry_msgs/msg/PoseStamped` | 左 TCP 命令对应位姿 |
| `/ee_commands/tcp_R/pose` | `geometry_msgs/msg/PoseStamped` | 右 TCP 命令对应位姿 |
| `/ee_commands/tcp_L/wrench` | `geometry_msgs/msg/WrenchStamped` | 左 TCP 命令 wrench（预留/可选） |
| `/ee_commands/tcp_R/wrench` | `geometry_msgs/msg/WrenchStamped` | 右 TCP 命令 wrench（预留/可选） |
| `/control/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 控制诊断与错误信息 |
| `/control/fault` | `diagnostic_msgs/msg/DiagnosticStatus` | 故障：`ERROR` 有原因，`OK` 表示已激活 |

### 1.3 生命周期事件

| Topic | 类型 | 发布者 |
|---|---|---|
| `/control/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | `/control` |
| `/planning/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | `/planning` |

### 1.4 节点间订阅关系（参考）

Planning 会订阅 Control 的状态，用于初始状态与执行协同：

- `/joint_states`、`/joint_command`、`/joint_external_effort`
- `/ee_states/tcp_L/pose`、`/ee_states/tcp_R/pose`
- `/control/diagnostics`、`/control/transition_event`

Fault monitor 订阅：`/control/fault`。

---

## 2. Service

### 2.1 业务接口（日常调用）

| Service | 类型 | 节点 | 用途 |
|---|---|---|---|
| `/control/get_control_cfg` | `robot_msgs/srv/GetControlCfg` | `/control` | 查询模式、关节名、限位 |
| `/control/switch_control_mode` | `robot_msgs/srv/SwitchControlMode` | `/control` | 切换 `control_mode` / `servoing_mode` / `rt_group` |
| `/control/hold` | `std_srvs/srv/Trigger` | `/control` | 停止跟随并保持当前位置 |
| `/control/recover` | `std_srvs/srv/Trigger` | `/control` | 故障后尝试恢复到 Active |
| `/control/refresh_state` | `std_srvs/srv/Trigger` | `/control` | 刷新机器人状态 |
| `/control/move_joint_groups` | `robot_msgs/srv/MoveJointGroups` | `/control` | 设置头部 / 躯干关节组绝对位置 |
| `/control/grippers/gripper_L/set_closed` | `std_srvs/srv/SetBool` | `/control` | 左夹爪：`true` 闭合 / `false` 张开 |
| `/control/grippers/gripper_R/set_closed` | `std_srvs/srv/SetBool` | `/control` | 右夹爪：`true` 闭合 / `false` 张开 |

`SwitchControlMode` 常用字段：

| 字段 | 取值 |
|---|---|
| `control_mode` | `TRAJECTORY=0`，`JOINT_DIRECT=1` |
| `servoing_mode` | `position` / `impedance` / `drag` / `idle` |
| `rt_group` | `A` 左臂 / `B` 右臂 / `AB` 双臂 |
| `arm` | 单臂切模式时用 `L` / `R`；整组切换时留空 |

### 2.2 生命周期（运维 / Apps 使用）

| Service | 类型 | 节点 |
|---|---|---|
| `/control/get_state` | `lifecycle_msgs/srv/GetState` | `/control` |
| `/control/change_state` | `lifecycle_msgs/srv/ChangeState` | `/control` |
| `/control/get_available_states` | `lifecycle_msgs/srv/GetAvailableStates` | `/control` |
| `/control/get_available_transitions` | `lifecycle_msgs/srv/GetAvailableTransitions` | `/control` |
| `/control/get_transition_graph` | `lifecycle_msgs/srv/GetAvailableTransitions` | `/control` |
| `/planning/get_state` | `lifecycle_msgs/srv/GetState` | `/planning` |
| `/planning/change_state` | `lifecycle_msgs/srv/ChangeState` | `/planning` |
| `/planning/get_available_states` | `lifecycle_msgs/srv/GetAvailableStates` | `/planning` |
| `/planning/get_available_transitions` | `lifecycle_msgs/srv/GetAvailableTransitions` | `/planning` |
| `/planning/get_transition_graph` | `lifecycle_msgs/srv/GetAvailableTransitions` | `/planning` |

常用检查：

```bash
ros2 lifecycle get /control
ros2 lifecycle get /planning
```

### 2.3 参数类 Service（一般不必手调）

各节点均有标准参数接口（`describe_parameters` / `get_parameters` / `set_parameters` / `list_parameters` 等）：

- `/control/*`
- `/planning/*`
- `/control_fault_monitor/*`

以及 `/control/get_type_description`、`/planning/get_type_description`。

---

## 3. Action

| Action | 类型 | 服务端 | 用途 |
|---|---|---|---|
| `/control/control_action` | `robot_msgs/action/ControlAction` | `/control` | 执行已有时间轨迹（点含 `time_from_start`） |
| `/planning/planning_action` | `robot_msgs/action/PlanningAction` | `/planning` | 关节/末端目标或路径点 → 规划并执行 |

关系：Planning 作为客户端会调用 `/control/control_action`；外部也可直接打 ControlAction。

**不属于 WBC 的 Action（示例）：**

- `/move/MoveRelativeCmd`
- `/navigation/WalkToTargetPose`
- `/server/ExecuteTaskById`、`/server/ExecuteTaskByPose`、`/server/StopMapping`
- `/slam/AuxiliaryLocation`、`/slam/StopMapping`

---

## 4. 快速对照（你当前终端里该认的名字）

### Topic（WBC）

```text
/control/joint_command
/control/trajectory
/control/diagnostics
/control/fault
/control/transition_event
/planning/transition_event
/joint_states
/joint_command
/joint_external_effort
/ee_states/tcp_L/pose
/ee_states/tcp_R/pose
/ee_states/tcp_L/wrench
/ee_states/tcp_R/wrench
/ee_commands/tcp_L/pose
/ee_commands/tcp_R/pose
/ee_commands/tcp_L/wrench
/ee_commands/tcp_R/wrench
```

### Service（WBC 业务）

```text
/control/get_control_cfg
/control/switch_control_mode
/control/hold
/control/recover
/control/refresh_state
/control/move_joint_groups
/control/grippers/gripper_L/set_closed
/control/grippers/gripper_R/set_closed
```

### Action（WBC）

```text
/control/control_action
/planning/planning_action
```

---

## 5. 常用自检命令

```bash
ros2 node list | rg 'control|planning'
ros2 node info /control
ros2 node info /planning
ros2 lifecycle get /control
ros2 lifecycle get /planning
ros2 topic echo /joint_states --once
ros2 service call /control/get_control_cfg robot_msgs/srv/GetControlCfg {}
```

发送流式命令前，先切模式（示例：双臂位置 + 轨迹模式）：

```bash
ros2 service call /control/switch_control_mode robot_msgs/srv/SwitchControlMode \
  "{control_mode: 0, servoing_mode: 'position', rt_group: 'AB', arm: ''}"
```
