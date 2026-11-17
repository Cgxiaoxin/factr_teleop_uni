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

## 当前目录结构

下列目录树按当前实现整理，展开主要运行文件与配置，省略重复的网格文件、测试文件和各包许可证文件。`leaders/`、`followers/` 是普通分组目录；其下带 `package.xml` 的目录才是 ROS 功能包。`teleop_mapping/` 和 `teleop_bringup/` 也分别是独立功能包。

```text
~/projects/factr_teleop_uni/
├── README.md                              # 安装、构建和使用入口
├── LICENSE                                # 项目许可证
├── THIRD_PARTY_NOTICES.md                  # 代码、模型和 SDK 来源说明
├── requirements.txt                       # 直接使用的 Python 依赖
├── .gitignore
├── docs/
│   ├── architecture.md                    # 本文：架构、接口和目录
│   ├── leader_setup.md                    # 主臂配置与操作
│   ├── robot_adaptation.md                # 新增主臂或从臂的方法
│   ├── wbc_bridge.md                      # WBC 运控路径
│   └── design/
│       ├── validation.md                  # 迁移范围与验证记录
│       └── dagger_port.md                 # HITL DAgger 迁入说明
├── third_party/
│   └── gento_sdk/                         # 天机厂商 SDK
│       ├── README.md
│       ├── VERSION
│       ├── include/                       # 本地 SDK 头文件，不提交 Git
│       └── lib/
│           ├── x86_64/                    # 本地动态库，不提交 Git
│           └── aarch64/                   # 当前只有说明文件，需另行提供库
└── ros2_ws/
    ├── src/
    │   ├── leaders/
    │   │   ├── factr_leader/              # FACTR 主臂控制包
    │   │   │   ├── package.xml
    │   │   │   ├── setup.py
    │   │   │   ├── setup.cfg
    │   │   │   ├── resource/factr_leader   # ament 包索引标记
    │   │   │   ├── factr_leader/
    │   │   │   │   ├── __init__.py
    │   │   │   │   ├── dynamixel_driver.py # 主臂舵机通信
    │   │   │   │   ├── dynamics.py         # 主臂动力学模型
    │   │   │   │   ├── control_core.py     # 补偿和单周期控制
    │   │   │   │   ├── state_machine.py    # 模式及状态转换
    │   │   │   │   ├── trajectory.py       # 轨迹生成
    │   │   │   │   ├── config.py           # 配置读取与校验
    │   │   │   │   ├── ros_driver.py       # 主臂 ROS 节点
    │   │   │   │   ├── launch_support.py   # 主臂启动构造与校验
    │   │   │   │   ├── readonly_check.py   # 只读硬件检查
    │   │   │   │   ├── low_current_check.py # 低电流检查
    │   │   │   │   ├── sync_trial.py       # 同步预览与诊断
    │   │   │   │   ├── teleop_trial.py     # 遥操记录
    │   │   │   │   └── torque_monitor.py   # 力矩诊断显示
    │   │   │   ├── config/
    │   │   │   │   ├── README.md
    │   │   │   │   ├── device_a/           # 实物主手 A
    │   │   │   │   │   ├── grav_comp_m6_left.yaml
    │   │   │   │   │   └── grav_comp_m6_right.yaml
    │   │   │   │   └── device_b/           # 实物主手 B
    │   │   │   │       ├── grav_comp_m6_left.yaml
    │   │   │   │       └── grav_comp_m6_right.yaml
    │   │   │   ├── launch/                # 单臂、双臂及受限调试启动
    │   │   │   └── test/
    │   │   │       └── fixtures/           # 测试用旧配置样本
    │   │   └── factr_leader_description/
    │   │       ├── package.xml
    │   │       ├── CMakeLists.txt
    │   │       ├── urdf/                  # 左右 M6 主臂模型
    │   │       └── meshes/leader/
    │   │           ├── left/
    │   │           └── right/
    │   ├── followers/
    │   │   ├── skye_robot_driver/         # 天机从臂驱动包
    │   │   │   ├── package.xml
    │   │   │   ├── CMakeLists.txt
    │   │   │   ├── include/skye_robot_driver/
    │   │   │   ├── src/                   # SDK 封装、ROS 节点与夹爪控制
    │   │   │   ├── srv/                   # 控制模式和运动速率服务
    │   │   │   ├── config/
    │   │   │   │   ├── skye_robot.yaml     # 从臂驱动基础参数
    │   │   │   │   └── profiles/
    │   │   │   │       ├── thor.yaml       # 从臂硬件配置
    │   │   │   │       └── orin.yaml
    │   │   │   ├── launch/
    │   │   │   │   └── skye_robot_driver.launch.py
    │   │   │   └── test/
    │   │   └── skye_robot_description/
    │   │       ├── package.xml
    │   │       ├── CMakeLists.txt
    │   │       ├── urdf/skye_m6.urdf
    │   │       └── meshes/follower/
    │   ├── teleop_mapping/                # 主从映射库包，不运行转发节点
    │   │   ├── package.xml
    │   │   ├── CMakeLists.txt              # 构建 C++ 库并安装 Python 模块
    │   │   ├── include/teleop_mapping/
    │   │   │   └── joint_mapping.hpp
    │   │   ├── src/joint_mapping.cpp       # 关节命令映射算法
    │   │   ├── teleop_mapping/
    │   │   │   ├── __init__.py
    │   │   │   └── joint_mapping.py        # 绝对标定及同步逆映射
    │   │   └── test/                       # C++ 和 Python 测试
    │   └── teleop_bringup/                 # 整套系统的配置与启动包
    │       ├── package.xml
    │       ├── CMakeLists.txt
    │       ├── launch/
    │       │   └── factr_skye.launch.py
    │       ├── config/
    │       │   ├── fastrtps_teleop.xml      # 共用 DDS 配置
    │       │   └── factr_skye/
    │       │       ├── device_a_skye_thor.yaml
    │       │       └── device_b_skye_orin.yaml
    │       └── test/
    ├── build/                             # 构建生成，不提交 Git
    ├── install/                           # 构建生成，不提交 Git
    └── log/                               # 构建或测试生成，不提交 Git
```

主臂参数按实物设备保存，从臂参数按从臂配置保存，两者之间的映射按具体组合保存。例如，`device_a_skye_thor.yaml` 只定义主手 A 与 Thor 从臂配置之间的对应关系，不重复存储整套主臂补偿或从臂通信参数。

## 后续扩展位置

以下是建议的扩展位置，**属于规划，尚未实现或创建**；名称可在具体型号和 SDK 确定后调整。

```text
ros2_ws/src/
├── leaders/
│   ├── <leader>_leader/                   # 新类型主臂驱动与控制
│   └── <leader>_leader_description/       # 对应主臂模型
├── followers/
│   ├── spirit_robot_driver/               # 千寻从臂适配
│   ├── spirit_robot_description/          # 按需要引入千寻模型
│   ├── rokae_robot_driver/                # 珞石从臂适配
│   └── rokae_robot_description/           # 按需要引入珞石模型
└── teleop_bringup/
    ├── launch/
    │   ├── factr_spirit.launch.py
    │   ├── factr_rokae.launch.py
    │   └── <leader>_<follower>.launch.py
    └── config/
        ├── factr_spirit/                  # 按主手设备和从臂型号细分映射
        ├── factr_rokae/
        └── <leader>_<follower>/
```

`<leader>` 和 `<follower>` 是占位符，实际使用时替换为主臂和从臂的名称。例如，`<leader>` 为 `factr` 时，主臂包名为 `factr_leader` 和 `factr_leader_description`；搭配 `skye` 从臂时，组合启动文件为 `factr_skye.launch.py`，组合配置目录为 `factr_skye/`。

新增从臂时，主要增加对应驱动、模型以及组合配置；映射方式适用时复用 `teleop_mapping`。若厂商已经提供可直接使用的模型包，可以声明依赖，不必重复复制资源。

新增同一类型的实物主手，可先在 `factr_leader/config/` 增加设备配置；电机协议、控制方式或关节数量明显不同时，再建立独立主臂包。不同运动学结构可能需要新增末端位姿映射或逆运动学，不能仅靠增加目录完成适配。具体接入步骤见[新增机器人说明](robot_adaptation.md)。

## 架构选择与迁移说明

采用独立项目、选择性复用原代码，便于保留已有主臂控制和天机调试成果，同时避免携带无关功能包与历史工具。原项目作为来源保留，新项目独立维护。

各部分分开的原因是：

- **主臂与从臂分开**：更换从臂品牌时，主臂舵机通信和自身补偿通常可以复用；更换主臂时，也不必重写从臂 SDK 封装。
- **控制与模型分开**：模型作为可安装资源提供，主臂补偿始终使用主臂自身模型，从臂模型按需供运动学等功能使用。
- **映射与启动分开**：`teleop_mapping` 负责动作和同步目标的转换，`teleop_bringup` 负责选择配置、启动节点和连接话题。当前保留 C++ 命令算法并提供 Python 同步接口，不额外增加转发节点。
- **设备配置与组合配置分开**：主臂标定、从臂通信、主从对应关系各有明确归属，便于复用设备配置并单独标定新组合。

初次迁移按以下顺序完成：

1. 检查原功能包、运行依赖、SDK 和许可证，确定保留与舍弃范围。
2. 新建独立项目和本地 Git 仓库，配置忽略规则。
3. 迁入并重命名主臂控制包，拆分主臂与天机从臂模型。
4. 迁入必要的天机驱动，提取映射算法，建立组合配置与启动入口。
5. 完成构建、相关测试、文档与首次本地提交。

迁移后的配置又按实物主手 `device_a/device_b` 与从臂 `thor/orin` 分别整理，本文目录树反映这一当前结构。详细迁移范围及验证结果见[迁移与验证记录](design/validation.md)，后续接入方法见[新增机器人说明](robot_adaptation.md)。软件验证不代表已完成千寻、珞石适配或真机验收。
