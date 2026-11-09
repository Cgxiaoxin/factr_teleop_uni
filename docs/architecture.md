# 架构和接口

本次有六个功能包：`factr_leader`、`factr_leader_description`、`skye_robot_driver`、`skye_robot_description`、`teleop_mapping`、`teleop_bringup`。

## 职责和数据流

```text
主臂舵机 ←→ factr_leader
                │ 主臂逻辑关节位置
                ↓
        skye_robot_driver → 调用 teleop_mapping 的 C++ 库 → 天机 SDK → 从臂
                │ 从臂原生关节反馈
                ↓
        factr_leader → 调用 teleop_mapping 的 Python 逆映射 → 主臂同步目标
```

`teleop_mapping` 是库包，不是额外转发节点。它不连接设备、不自行发布命令。原有映射公式移出天机 SDK 核心，驱动仍负责每侧参考姿态、消息接收、超时保持和最终硬件限位。这个安排保留了原有会话行为，也避免增加一跳通信。

主臂物理舵机方向由 `dynamixel.joint_signs` 处理；主臂与从臂之间的方向由组合配置处理，两者不是同一层参数。

当前七轴 C++ 命令映射保留：绝对映射、相对映射、角度跨 ±π 连续处理、软限位、限位离合和偏移调整。相对映射首次收到命令时记录两侧参考姿态，首帧不因主臂残余误差跳动。

同步转换使用 `sync_joint_order`、`sync_joint_signs`、`sync_joint_offsets`：

```text
follower[i] = signs[i] × leader[order[i]] + offsets[i]
```

主臂同步调用这个关系的逆变换。现有 Device A＋Thor、Device B＋Orin 组合显式使用恒等同步，保持旧流程。特别是 Device B＋Orin 的相对命令腕部反向，不自动当作绝对标定用于同步。新组合需要重新标定并验证。

## 配置归属

| 位置 | 内容 |
|---|---|
| `factr_leader/config/{device_a,device_b}` | 按实物主手分组的舵机、串口、主臂模型、补偿、主臂限位、轨迹及反馈超时 |
| `skye_robot_driver/config` | SDK 通信、从臂硬件限位、控制模式、夹爪、命令超时 |
| `teleop_bringup/config/factr_skye` | 主从顺序、方向、偏移、相对映射选项和同步标定 |
| `teleop_bringup/config/fastrtps_teleop.xml` | 整套系统使用的 DDS 配置，尊重已设置的环境变量 |
| 项目根目录 `config/local` | 不提交的设备配置副本；由启动参数选择 |

主臂单独启动和组合启动均使用 `leader_device=device_a|device_b` 选择实物主手，默认 Device A。组合启动另外使用 `follower_profile=thor|orin` 选择天机从臂控制器配置，默认 Thor。两个选择互相独立。

主臂文件覆盖参数为 `left_config/right_config`。组合映射优先使用显式 `pairing_config`，否则读取 `teleop_bringup/config/factr_skye/{leader_device}_skye_{follower_profile}.yaml`。已提供 Device A＋Thor、Device B＋Orin 两份历史映射；Device A＋Orin 等其他组合需要显式提供已标定的映射，缺少文件时在启动节点前报错。不能仅凭控制器类型选取另一套主手的映射。

原主臂 `robot_profile` 和组合启动 `hardware_profile` 参数已替换，不保留别名。天机驱动单独启动的 `hardware_profile` 仅选择从臂配置，保持原接口。

## 组合启动的话题

表中 `{side}` 为 `left` 或 `right`。

| 接口 | 类型 | 语义 |
|---|---|---|
| `/follower/{side}/joint_states` | JointState | 从臂原生关节反馈，rad；不套命令映射 |
| `/leader/{side}/command` | JointState | 主臂逻辑关节位置，由驱动内调用映射库一次 |
| `/leader/{side}/gripper_command` | JointState | 原主臂归一化夹爪开合命令，具体含义由夹爪桥接处理 |
| `/follower/{side}/command_absolute` | JointState | 从臂绝对目标路径，不经过相对映射 |
| `/follower/{side}/action_applied` | JointState | 驱动实际接受并发送的目标 |
| `/{side}_leader_arm/current_state` | JointState | 主臂实测状态 |
| `/{side}_leader_arm/target_joint_state` | JointState | 主臂轨迹或保持参考 |
| `/{side}_joint_move` | JointState | IDLE 下的主臂独立走位，不授予从臂遥操权限 |
| `/mode/switch_sync` | String | 同步请求，data 为 switch_sync |
| `/mode/switch_teleop` | String | 遥操请求，data 为 switch_teleop |
| `/mode/switch_stop` | String | 主臂停止请求，data 为 switch_stop |

当前从臂反馈名称严格为 `l_j1..l_j7` 或 `r_j1..r_j7`，position 为七个有限值。主臂检查非零时间戳、消息年龄及接收后的单调时间。状态 QoS 为 RELIABLE、VOLATILE、depth 1；关节命令为 BEST_EFFORT、VOLATILE、depth 1。模式请求 RELIABLE、depth 10。

## 运行边界

- 主臂启动先保持 Torque Disable；取得新鲜从臂反馈并收到同步请求才使能。
- 主臂完成轨迹并稳定保持后，才允许进入遥操。
- 主臂停止会失能并停止发命令。天机驱动沿用命令超时保持，默认阈值 0.5 秒，检查周期 50 ms；这不等于即时急停，且原检查使用 ROS 时钟。
- 即时从臂停止入口是 `/follower/stop_motion` 和 `/follower/emergency_stop`（Trigger 服务），返回结果必须检查；前者退出控制模式后，恢复需要通过 set_mode 重新进入所需模式。
- 迁移保留双侧独立状态机和共享模式请求，没有新增双臂同步完成的统一屏障。一侧失败时另一侧可能已就绪，操作员需要检查两侧状态。
- 主臂重力补偿一直使用主臂模型。从臂力反馈尚未实现，启用请求会被拒绝。
- 控制核心仍按七个臂关节和一个夹爪实现，不是任意自由度通用控制器。
