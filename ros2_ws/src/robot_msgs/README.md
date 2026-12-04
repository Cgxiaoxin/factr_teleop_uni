# WBC ROS 2 接口使用说明

WBC 为模型推理、遥操作和预定义任务提供统一的机器人控制接口。外部程序可发送关节目标、末端目标或带时间的轨迹，并通过 ROS 2 订阅机器人状态。当前适配 Gento 和 Rokae 双臂机器人。

| 阅读目的 | 章节 |
|---|---|
| 了解功能与接入流程 | [项目概览](#0-项目概览) |
| 编译工作区、启动 PNC 和面板 | [编译与启动](#03-编译与启动) |
| 选择遥操、推理或准备位接口 | [API 选用](#1-api-选用) |
| 提交单次任务、查询结果与取消 | [单次命令](#2-单次命令action) |
| 发送轨迹与关节流 | [流式命令](#3-流式命令topic) |
| 切换模式、操作设备或恢复故障 | [模式、设备操作与故障恢复](#4-模式设备操作与故障恢复) |
| 获取观测与命令反馈 | [读取状态](#5-读取状态) |
| 查询关节、基座和末端名称 | [机器人名称参考](#6-机器人名称参考) |

## 0. 项目概览

### 0.1 功能范围

| 能力 | 使用方式 |
|---|---|
| 关节与末端遥操作 | 持续发送关节命令或单点末端目标 |
| 模型动作序列 | 发送带时间的关节或末端轨迹 |
| 单目标与路径点执行 | 提交一次 Action，读取进度、结果或取消 |
| 双臂模式管理 | 分别设置左右臂的位置、阻抗、拖动或空闲模式 |
| 夹爪及辅助关节 | 控制夹爪开闭，设置头部和躯干位置 |
| 状态反馈 | 订阅关节、TCP 位姿、已发送命令及控制状态 |

实时轨迹和关节流用于左右机械臂。头部与躯干通过独立 Service 设置。力控和接触模式字段为预留，当前不用于执行。

### 0.2 使用总览

启动 PNC 后即可接入遥操作与模型推理。Python 客户端示例位于 `$(ros2 pkg prefix robot_msgs)/share/robot_msgs/examples/`。下文使用默认 ROS 命名空间。

| 阶段 | 操作 | 说明 |
|---|---|---|
| 启动 | 加载环境，按需编译，启动 PNC 并检查状态 | 本文 §0.3 |
| 接入 | 选择接口、设置模式；需要准备位时先执行单次任务 | 本文 §1、§2、§4 |
| 运行 | 发送目标，读取反馈、Action 结果或取消 | 本文 §2、§3、§5 |
| 结束 | 停止请求，按需关闭或恢复服务 | `wbc_docs/DEPLOYMENT.md`，章节“7.4 停止与恢复” |

### 0.3 编译与启动

下列命令使用默认工作区和虚拟环境。首次安装依赖见 `wbc_docs/DEPLOYMENT.md` 第 1–5 节。

1. **加载环境。** Thor 使用 Ubuntu 24.04 / Jazzy。Ubuntu 22.04 的第一条命令使用 `humble`。

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/venvs/x_wbc/bin/activate
   ```

2. **按需编译。** 仅首次构建、更新影响构建的源码或依赖，或切换构建环境时需要编译。已有可用的安装时，直接跳到第 3 步启动。

   ```bash
   cd ~/wbc_ws/x_wbc
   colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

   构建问题见 [部署指南的常见问题](../wbc_docs/DEPLOYMENT.md#9-常见问题)。

3. **启动。** 以下以 Thor 为例，按需选择一条命令。

   仅启动 PNC
   ```bash
   ~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup
   ```

   同时启动 PNC 和面板
   ```bash
   ~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup operator_panel:=true
   ```

   PNC 已运行时，单独打开面板
   ```bash
   ~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor panel
   ```

   保持 PNC 启动终端运行。其他机型使用同目录下的 `pnc_gento_orin`、`pnc_rokae` 或 `pnc_shadow`。面板需要 `python3-tk` 和可显示图形的终端。

   在另一个终端检查节点状态。两者均显示 `active` 后即可接入。

   ```bash
   source ~/wbc_ws/x_wbc/install/setup.bash
   ros2 lifecycle get /control
   ros2 lifecycle get /planning
   ```

## 1. API 选用

相关节点须已启动。发送流式命令前，显式调用 `/control/switch_control_mode`，选择 `rt_group`、`control_mode` 和 `servoing_mode`；等待 `success=true` 后再发送（见 §4.1）。

| 用途 | ROS 名称 | 类型 | control_mode |
|---|---|---|---|
| teleop-joint：关节遥操作 | `/control/joint_command` | `robot_msgs/msg/JointCommand` | JOINT_DIRECT |
| teleop-ee：末端遥操作 | `/control/trajectory` | `robot_msgs/msg/Trajectory` | TRAJECTORY |
| inference-joint：推理关节轨迹 | `/control/trajectory` | `robot_msgs/msg/Trajectory` | TRAJECTORY |
| inference-ee：推理末端轨迹 | `/control/trajectory` | `robot_msgs/msg/Trajectory` | TRAJECTORY |
| 预先到达准备位 | `/planning/planning_action` | `robot_msgs/action/PlanningAction` | TRAJECTORY |
| 单次执行已有时间轨迹 | `/control/control_action` | `robot_msgs/action/ControlAction` | TRAJECTORY |
| 单独开闭夹爪 | `/control/grippers/<name>/set_closed` | `std_srvs/srv/SetBool` | — |
| 设置头部、躯干位置 | `/control/move_joint_groups` | `robot_msgs/srv/MoveJointGroups` | — |

前四项为流式命令；两种 Action 和设备 Service 为单次命令。

### 1.1 teleop-joint

发布 JointCommand，数据格式见 §3.2。

| 字段 | 填写方法 |
|---|---|
| `header.stamp` | 命令发送时刻 |
| `name[]` | 关节名称 |
| `position[]` | 按 `name` 顺序填写关节角 |
| `velocity[]` | 可留空，按 `position[]` 跟随 |
| `effort[]` | 留空 |

### 1.2 teleop-ee

发布 Trajectory：

| 字段 | 填写方法 |
|---|---|
| `header.stamp` | 命令发送时刻 |
| `source` | `TELEOP` |
| `frame_names[]` | tcp_L、tcp_R |
| `points[]` | 单点填充 |
| `points[0].cartesian_point.poses[]` | 按 frame_names 顺序填写位姿 |
| `points[0].time_from_start[]` | 留空 |

| 参考基座 | header.frame_id | poses 的坐标定义 |
|---|---|---|
| 整机基座 | `base_link` | 所有目标位姿相对当前机器人的整机基座 |
| 各自臂基座 | `arm_base` | tcp_L 相对左臂基座，tcp_R 相对右臂基座 |

实际基座和 TCP 名称见 §6。

### 1.3 inference-joint

发布 Trajectory：

| 字段 | 填写方法 |
|---|---|
| `header.stamp` | 推理输入观测的时间戳，建议采用 joint_states.header.stamp |
| `source` | `INFERENCE` |
| `joint_names[]` | 关节名称 |
| `points[].joint_point.positions[]` | 按 joint_names 顺序填写各点关节位置 |
| `points[].time_from_start[]` | 必填，各点相对时间原点的目标时间，见 §3.1.2 |

### 1.4 inference-ee

发布 Trajectory：

| 字段 | 填写方法 |
|---|---|
| `header.stamp` | 推理输入观测的时间戳，见 §1.3 |
| `header.frame_id` | 目标位姿的参考基座，按 §1.2 选择 |
| `source` | `INFERENCE` |
| `frame_names[]` | tcp_L、tcp_R |
| `points[].cartesian_point.poses[]` | 按 frame_names 顺序填写各点末端位姿 |
| `joint_names[]`、`points[].joint_point.positions[]` | 可选，关节名称及对应位置，用于构型引导 |
| `points[].time_from_start[]` | 必填，各点相对时间原点的目标时间，见 §3.1.2 |

### 1.5 预先到达初始准备位

通过 PlanningAction 的 Goal.primitive 指定准备位：

| 准备位类型 | task_type | 名称与目标 |
|---|---|---|
| 关节位置 | `joint_path` | joint_names：关节名称；GeometricPoint.joint_positions：准备位关节位置 |
| 末端位姿 | `cartesian_path` | frame_id：参考基座；frame_names：末端名称；GeometricPoint.poses：准备位位姿 |

| 项目 | 填写或处理方式 |
|---|---|
| `paths[]` | 单段路径，其 points 包含一个 GeometricPoint |
| `speed_scale` | `(0,1]` |
| 到达时间 | 无需填写 |
| 后续流式输入 | 按 §2.3 确认准备位后发送 |

## 2. 单次命令（Action）

单个 Goal 对应一次请求，支持进度反馈、结果查询和取消。切换请求前须取消当前 Goal，并等待终态。

### 2.1 到达目标或经过路径点

`/planning/planning_action` 支持关节/末端单目标及顺序路径点的时间最优执行。Goal.primitive 指定几何目标或路径，各点不含到达时间。

| Primitive 字段 | 填写方法 |
|---|---|
| `task_type` | `joint_path`：关节路径；`cartesian_path`：末端路径 |
| `speed_scale` | 必填速度倍率 `(0,1]`；1 为配置速度，0.5 为半速 |
| `frame_id` | 末端位姿的参考坐标系；关节路径留空 |
| `joint_names[]` | 各点关节位置的名称顺序 |
| `frame_names[]` | 各点末端位姿的名称顺序 |
| `paths[]` | 几何路径段，每段至少包含一个 GeometricPoint |
| `mode_schedule[]` | 接触等模式调度预留，留空 |

每段路径的 `points[]` 按路径点顺序排列，元素类型为 `robot_msgs/msg/GeometricPoint`：

| task_type | 每个点必填的数据 | 可选数据 |
|---|---|---|
| `joint_path` | `joint_positions[]`：目标关节位置，按 Primitive.joint_names 的顺序填写；旋转关节 rad，移动关节 m | 无；poses 留空 |
| `cartesian_path` | `poses[]`：目标末端位姿，按 Primitive.frame_names 的顺序填写，坐标系为 Primitive.frame_id；位置 m、四元数 xyzw | `joint_positions[]`：按 Primitive.joint_names 填写的构型引导 |


`joint_path` 可指定一个或多个关节，每个点按 `joint_names` 的顺序填写目标位置，未指定的关节保持。请求的关节或 TCP 须在 Planning 和 Control 支持范围内。末端路径按目标 TCP 选择臂，构型引导使用所引导臂的完整关节位置。

| 路径结构 | 含义与要求 |
|---|---|
| 单段、单点 | 单目标到达 |
| 单段、多点 | 按顺序指定路径点 |
| 多段 joint_path | 相邻路径段的末点与首点必须相同 |
| 多段 cartesian_path | 各段按 paths 数组顺序组成路径 |

Feedback.phase 为 `planning`（规划中）或 `executing`（执行中）；结果与取消见 §2.3。

### 2.2 执行已有轨迹

`/control/control_action` 执行 Goal.trajectory 指定的 Trajectory（格式见 §3.1）。每个轨迹点须填写 `time_from_start`。Feedback.reference_index/reference_time 分别表示轨迹点索引和相对时间。

### 2.3 确认完成与取消

遥操和模型推理使用 Topic 持续发送目标，无需等待逐条结果。以下规则用于准备位或已有轨迹的单次 Action 请求。

| 使用场景 | 调用方处理 |
|---|---|
| 到达准备位后开始遥操或推理 | 等待 PlanningAction 成功，再通过 `/joint_states` 或 TCP 位姿确认准备位 |
| 检查单次轨迹结果 | 等待 ControlAction 结果。成功表示参考已消费到末点并生成对应目标。需要确认实际位置时读取 `/joint_states` 或 TCP 位姿 |
| 中止或更换单次请求 | 请求取消，收到取消终态后再提交新请求 |
| 请求失败 | 读取 failure_kind 和 message，处理原因后重新提交 |

两个 Action 使用相同的结果字段：

| 字段 | 取值与用途 |
|---|---|
| `state` | `succeeded`：成功；`failed`：失败；`cancelled`：已取消 |
| `failure_kind` | 失败时为 `invalid_input`（输入错误）、`timeout`（超时）或 `error`（运行错误）；其他情况为空 |
| `message` | 结果说明，用于显示或排查失败 |

Python 客户端通过 `get_result_async()` 获取结果，通过 `cancel_goal_async()` 请求取消；取消请求被接受后仍需等待最终结果。`superseded` 为保留值，当前不使用。

## 3. 流式命令（Topic）

### 3.1 轨迹

Topic：`/control/trajectory`；消息：`robot_msgs/msg/Trajectory`；control_mode：TRAJECTORY。停止发布后保持末目标。QoS：**RELIABLE、VOLATILE、KEEP_LAST(1)**。

#### 3.1.1 消息字段

| 字段 | 含义 |
|---|---|
| `header.stamp` | 生成该轨迹所用观测的时间戳；TELEOP 可用发出时刻 |
| `header.frame_id` | 末端位姿的参考坐标系，可选整机/左右臂基座或虚拟 arm_base，见 §6；纯关节轨迹可空 |
| `source` | 来源：`PLANNING=0` 规划、`INFERENCE=1` 模型推理、`TELEOP=2` 遥操 |
| `task_type` | 预留，留空 |
| `joint_names[]` | 关节名称，与每个点的 `joint_point` 数组一一对应 |
| `frame_names[]` | 末端名称，与每个点的 `cartesian_point` 数组一一对应 |
| `points[]` | 轨迹点序列；TELEOP 为无时间单点，PLANNING/INFERENCE 为带时间的轨迹点 |

每个 `robot_msgs/msg/TrajectoryPoint` 表示一个时刻，可同时包含关节与多个末端：

| 字段 | 含义 |
|---|---|
| `time_from_start[]` | 该点相对约定时间原点的预计到达增量，填写方法见 §3.1.2 |
| `joint_point.positions[]` | 关节位置；与末端位姿同时提供时用于构型引导。旋转关节 rad，移动关节 m；夹爪为开度 [0,1] |
| `joint_point.velocities[]` | 可选速度，rad/s 或 m/s |
| `joint_point.accelerations[]` | 可选加速度，rad/s² 或 m/s² |
| `cartesian_point.poses[]` | 末端位姿，位置 m、四元数 xyzw |
| `cartesian_point.velocities[]` | 可选 Twist，线速度 m/s、角速度 rad/s |
| `cartesian_point.accelerations[]` | 可选 Accel，线加速度 m/s²、角加速度 rad/s² |
| `joint_point.effort[]`、`wrenches[]`、`mode[]` | 力与接触模式预留，留空 |

#### 3.1.2 时间

header.stamp 使用 ROS 时间，类型为 `builtin_interfaces/msg/Time`，由 sec、nanosec 组成。

| 来源 | header.stamp | time_from_start |
|---|---|---|
| PLANNING / INFERENCE | 继承输入观测的 ROS 时间戳，建议采用 joint_states.header.stamp | 必须提供 |
| TELEOP | 命令发出时的 ROS 时间：node.get_clock().now().to_msg() | 留空 |

默认时间约定下，time_from_start 表示相对 header.stamp 的预计到达时间增量。连续 chunk 的填写示例：

| chunk | header.stamp（ROS Time） | time_from_start | 预计到达时刻（ROS Time） |
|---|---|---|---|
| 第一次 | `{sec: 1794362400, nanosec: 0}` | 0.1 / 0.2 s | `{sec: 1794362400, nanosec: 100000000}` / `{sec: 1794362400, nanosec: 200000000}` |
| 第二次 | `{sec: 1794362400, nanosec: 100000000}` | 0.1 / 0.2 s | `{sec: 1794362400, nanosec: 200000000}` / `{sec: 1794362400, nanosec: 300000000}` |

time_from_start 为至多一个 Duration 元素的数组。例如，100 ms 填写为 `[Duration(sec=0, nanosec=100000000)]`；TELEOP 填写 `[]`。首点不要求为零，各点时间非负、严格递增，间隔可不均匀。

### 3.2 关节位置

Topic：`/control/joint_command`；消息：`robot_msgs/msg/JointCommand`；control_mode：JOINT_DIRECT。

| 字段 | 填写方法 |
|---|---|
| `header.stamp` | 发出关节命令的时间 |
| `name[]` | 关节名称，见 §6 |
| `position[]` | 与 name 对应的关节位置，旋转关节 rad、移动关节 m |
| `velocity[]` | 可留空，当前跟随以 `position[]` 为准 |
| `effort[]` | 预留，留空 |

停止发布后保持末目标。关节目标越限时，系统发出告警，越限关节的目标限制到最近边界，其他关节照常跟随。QoS：**BEST_EFFORT、VOLATILE、KEEP_LAST(1)**。

## 4. 模式、设备操作与故障恢复

### 4.1 查询和切换模式

| Service 名称 | 类型 | 请求与响应 |
|---|---|---|
| `/control/get_control_cfg` | `robot_msgs/srv/GetControlCfg` | 空请求；返回模式、关节名和设备限位 |
| `/control/switch_control_mode` | `robot_msgs/srv/SwitchControlMode` | 设置执行方式和设备模式，取值见下表；返回 success/message |
| `/control/hold` | `std_srvs/srv/Trigger` | 空请求；停止当前跟随并保持位置 |

SwitchControlMode 请求：

| 字段 | 可选值 |
|---|---|
| `control_mode` | `TRAJECTORY=0`：轨迹输入；`JOINT_DIRECT=1`：关节流式输入 |
| `servoing_mode` | `position` 位置、`impedance` 阻抗、`drag` 拖动、`idle` 空闲 |
| `rt_group` | `A` 左臂、`B` 右臂、`AB` 双臂；`W` 全身预留，当前不可选择。空字符串保留当前配置 |
| `arm` | `L` / `R` 单独切换某臂设备模式；选择 rt_group 时留空 |

`control_mode` 对双臂生效。实时参考支持左右臂关节及 TCP；头部、躯干使用 §4.3 的 Service。

| 场景 | 行为或调用条件 |
|---|---|
| position / impedance | 接受该臂的参考；无新目标时保持切换时的位置 |
| drag / idle | 不接受该臂的参考，继续发布观测 |
| 单臂模式切换 | 保留另一臂的 SDK 模式；当前参考停止，需要重新下发 |
| Action 正在执行 | 实际切换 RT 组、TRAJECTORY / JOINT_DIRECT 或伺服模式时，当前 Goal 返回失败并说明中断原因。重复请求当前配置时，Goal 继续执行 |

整组切换选择单臂 RT 配置时，另一臂进入位置保持。若请求切换为 `idle`，两臂均进入 `idle`。

GetControlCfg 的 `rt_group` 返回当前生效的 PNC 组，同时适用于规划和实时执行。`arm_names/arm_servoing_modes` 按索引返回左右臂模式。

| 输入与配置的关系 | 处理方式 |
|---|---|
| 少于已配置关节 | 未提供关节保持最后下发目标；没有历史命令时使用当前观测 |
| 少于已配置末端 | 未指定末端的臂保持关节目标 |
| 包含配置外关节或末端 | 整条命令被拒绝，当前参考继续生效。已接收的 Action 通过 Result 返回原因，流式输入通过 `/control/diagnostics` 报告 |

Goal 在接收阶段被拒绝时，调用方收到标准 ROS Action 拒绝响应。重复切换到相同配置和模式会直接成功。模式或配置实际变化后，重新发送目标。

GetControlCfg 返回设备限位：位置限位按 `position_limit_names/position_lower/position_upper` 对齐，速度限位按 `velocity_limit_names/velocity_limits` 对齐，单位见 §3.1。

### 4.2 单独控制夹爪开闭

调用 `/control/grippers/<name>/set_closed`，类型为 `std_srvs/srv/SetBool`：

| 请求 | 含义 |
|---|---|
| `data=true` | 闭合 |
| `data=false` | 张开 |

`success=true` 表示夹爪下发事务已成功返回。目标相同时可跳过重复写入。实际开度通过 `/joint_states` 查看。夹爪名称见 §6。

### 4.3 设置头部、躯干位置

按关节名称设置头部或躯干位置。Control 处于 Active 时，要求双臂为 `idle`，并等待设备完成。配置后的 Inactive 状态可用于前置操作。

| Service 名称 | 类型 | 请求 |
|---|---|---|
| `/control/move_joint_groups` | `robot_msgs/srv/MoveJointGroups` | joint_names/positions：完整头部或躯干关节组及绝对位置 |
| `/control/refresh_state` | `std_srvs/srv/Trigger` | 空请求，刷新机器人状态 |

| wait | 返回时机 |
|---|---|
| `[]` | 默认 true，等待设备完成 |
| `[true]` | 设备完成后返回 |
| `[false]` | 目标提交后返回，仅用于 Inactive |

Service 的 success/message 表示请求结果和说明；MoveJointGroups 的 failure_kind 取值见 §2.3。

### 4.4 查询状态与恢复

| ROS 名称 | 类型 | 用途 |
|---|---|---|
| `/control/get_state` | `lifecycle_msgs/srv/GetState` | 查询生命周期状态 |
| `/control/fault` | `diagnostic_msgs/msg/DiagnosticStatus` | `ERROR` 提供故障原因，`OK` 表示 Control 已激活；订阅使用 RELIABLE、TRANSIENT_LOCAL、KEEP_LAST(1) |
| `/control/recover` | `std_srvs/srv/Trigger` | 空请求；尝试恢复 Control。响应的 `success` 表示 Control 已 Active，`message` 提供结果或失败原因 |

恢复前停止发布参考并确认设备状态。恢复成功后可发送新参考。恢复失败时，按返回原因检查设备告警和连接，再重试。

## 5. 读取状态

订阅 `/control/mode_state`（`robot_msgs/msg/ControlModeState`）可记录实际模式切换成功后的命令模式、RT 组及左右臂伺服模式。录制开始时可调用 `/control/get_control_cfg` 取得完整配置。

| Topic 名称 | 类型 | 内容 |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 实际关节位置、速度、测量力矩，以及夹爪开度 |
| `/joint_external_effort` | `sensor_msgs/msg/JointState` | 关节外力矩估计，使用 name/effort 字段 |
| `/joint_command` | `sensor_msgs/msg/JointState` | 已发送的关节位置和夹爪目标 |
| `/ee_states/tcp_L/pose` | `geometry_msgs/msg/PoseStamped` | 实际左 TCP 位姿 |
| `/ee_states/tcp_R/pose` | `geometry_msgs/msg/PoseStamped` | 实际右 TCP 位姿 |
| `/ee_commands/tcp_L/pose` | `geometry_msgs/msg/PoseStamped` | 已发送命令对应的左 TCP 位姿 |
| `/ee_commands/tcp_R/pose` | `geometry_msgs/msg/PoseStamped` | 已发送命令对应的右 TCP 位姿 |
| `/control/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 控制状态和错误信息 |

TCP 反馈和已发送命令位姿均以整机基座表示，坐标系由 PoseStamped.header.frame_id 标识。

机械臂与夹爪 JointState 可分消息发布，关节数据按 `name` 关联。

| 数据 | header.stamp 定义 |
|---|---|
| 观测 | 信息源获取时刻 |
| 由关节状态计算的 TCP 位姿 | 对应关节观测的来源时间 |
| 已发送命令 | 命令实际发送时刻 |

外力矩与夹爪反馈依设备能力提供；已发送 TCP 位姿为可选反馈项；末端六维力为预留。

QoS：**RELIABLE、VOLATILE、KEEP_LAST(10)**。

## 6. 机器人名称参考

每侧按七个臂关节加一个夹爪列出；夹爪位置为归一化开度 [0,1]。TCP 名称固定为 `tcp_L`、`tcp_R`。

### 6.1 Gento

| 序号 | 左侧 joint_names | 右侧 joint_names |
|---|---|---|
| 1 | `Joint1_L` | `Joint1_R` |
| 2 | `Joint2_L` | `Joint2_R` |
| 3 | `Joint3_L` | `Joint3_R` |
| 4 | `Joint4_L` | `Joint4_R` |
| 5 | `Joint5_L` | `Joint5_R` |
| 6 | `Joint6_L` | `Joint6_R` |
| 7 | `Joint7_L` | `Joint7_R` |
| 8（夹爪） | `gripper_L` | `gripper_R` |

`Trajectory.header.frame_id` 与 `Primitive.frame_id` 可选：

| 参考坐标系 | frame_id | 位姿的参照基座 |
|---|---|---|
| 整机基座 | `base_link` | 所有末端相对整机基座 |
| 左臂基座 | `Base_L` | 所有末端相对左臂基座 |
| 右臂基座 | `Base_R` | 所有末端相对右臂基座 |
| 各自臂基座（虚拟） | `arm_base` | tcp_L 相对 Base_L，tcp_R 相对 Base_R |

| 末端 | 法兰 frame | TCP 名称（frame_names） |
|---|---|---|
| 左侧 | `flange_L` | `tcp_L` |
| 右侧 | `flange_R` | `tcp_R` |

| 部位 | 序号（根 → 叶） | joint_names | 单位 |
|---|---|---|---|
| 躯干 | 1 | `waist_joint_1` | m |
| 躯干 | 2 | `waist_joint_2` | rad |
| 躯干 | 3 | `waist_joint_3` | rad |
| 头部 | 1 | `Head_J1_Joint` | rad |
| 头部 | 2 | `Head_J2_Joint` | rad |

### 6.2 Rokae

| 序号 | 左侧 joint_names | 右侧 joint_names |
|---|---|---|
| 1 | `AR5-5_08L-W4C1C9-ZY2_joint_1` | `AR5-5_08R-W4C1C9-ZY2_joint_1` |
| 2 | `AR5-5_08L-W4C1C9-ZY2_joint_2` | `AR5-5_08R-W4C1C9-ZY2_joint_2` |
| 3 | `AR5-5_08L-W4C1C9-ZY2_joint_3` | `AR5-5_08R-W4C1C9-ZY2_joint_3` |
| 4 | `AR5-5_08L-W4C1C9-ZY2_joint_4` | `AR5-5_08R-W4C1C9-ZY2_joint_4` |
| 5 | `AR5-5_08L-W4C1C9-ZY2_joint_5` | `AR5-5_08R-W4C1C9-ZY2_joint_5` |
| 6 | `AR5-5_08L-W4C1C9-ZY2_joint_6` | `AR5-5_08R-W4C1C9-ZY2_joint_6` |
| 7 | `AR5-5_08L-W4C1C9-ZY2_joint_7` | `AR5-5_08R-W4C1C9-ZY2_joint_7` |
| 8（夹爪） | `gripper_L` | `gripper_R` |

`Trajectory.header.frame_id` 与 `Primitive.frame_id` 可选：

| 参考坐标系 | frame_id | 位姿的参照基座 |
|---|---|---|
| 整机基座 | `base_link`、`Chassis_link` | 所有末端相对整机基座 |
| 左臂基座 | `AR5-5_08L-W4C1C9-ZY2_base` | 所有末端相对左臂基座 |
| 右臂基座 | `AR5-5_08R-W4C1C9-ZY2_base` | 所有末端相对右臂基座 |
| 各自臂基座（虚拟） | `arm_base` | tcp_L 相对左臂基座，tcp_R 相对右臂基座 |

| 末端 | 法兰 frame | TCP 名称（frame_names） |
|---|---|---|
| 左侧 | `AR5-5_08L-W4C1C9-ZY2_flan_link` | `tcp_L` |
| 右侧 | `AR5-5_08R-W4C1C9-ZY2_flan_link` | `tcp_R` |

| 部位 | 序号（根 → 叶） | joint_names | 单位 |
|---|---|---|---|
| 躯干 | 1 | `Calf-joint` | rad |
| 躯干 | 2 | `Thigh-joint` | rad |
| 躯干 | 3 | `Waist-joint` | rad |
| 躯干 | 4 | `Chest-joint` | rad |
| 头部 | 1 | `Neck-joint` | rad |
| 头部 | 2 | `Head-joint` | rad |
