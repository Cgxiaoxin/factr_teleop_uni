# FACTR Teleop Uni

基于 FACTR 控制思路的独立 ROS 2 遥操作项目。将主臂、从臂、运动映射和组合启动分开，便于后续接入不同机器人。本项目不是 FACTR 上游官方仓库。

当前代码支持范围：FACTR M6 主臂，以及从原项目迁入的天机 Skye/Gento 双臂与 DM4310／Robotiq 夹爪。千寻和珞石尚未实现。软件迁移与真机验收分开记录，迁移结果见 [验证记录](docs/validation.md)。

## 目录

```text
docs/                               使用、架构、扩展及验证说明
third_party/gento_sdk/               天机 SDK；头文件和库仅保留在本地
ros2_ws/src/
  leaders/factr_leader/              主臂控制、标定检查和诊断
  leaders/factr_leader_description/  主臂模型
  followers/skye_robot_driver/       天机 SDK 驱动和夹爪
  followers/skye_robot_description/  天机从臂模型
  teleop_mapping/                    独立映射库，含 C++ 和 Python 接口
  teleop_bringup/                    组合配置和系统启动
```

`leaders` 和 `followers` 是分组目录；其下的目录才是 ROS 功能包。项目只有以上六个包。

## 环境与构建

基线环境为 Ubuntu 22.04、ROS 2 Humble、Python 3.10，使用系统 Python。需要 ROS 的 rclpy/rclcpp、launch_ros、ament 构建及测试组件，以及 NumPy、PyYAML、Pinocchio、Ruckig、Dynamixel SDK。`package.xml` 列出 ROS 依赖，`requirements.txt` 列出直接使用的 Python 库；本机实际版本记录在验证说明中。

在已配置 ROS 的机器上，可先用 rosdep 检查依赖。Ruckig 若未安装，需另外安装兼容的 Python 包，不要仅凭 colcon 构建成功判断运行依赖完整。

```bash
cd ~/projects/factr_teleop_uni/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

完整构建需要天机 SDK 头文件和当前 CPU 架构的 `libGentoSDK.so`。本地已复制 x86_64 版本；从 GitLab 克隆的项目不包含 SDK 载荷，按 [SDK 说明](third_party/gento_sdk/README.md) 自行放入。

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

SDK 位于其他目录时，在构建命令中追加 `-DGENTO_SDK_ROOT=/实际路径/gento_sdk`。
只构建主臂、不使用天机时：

```bash
colcon build --symlink-install --packages-up-to factr_leader
```

## 查看入口与测试

以下命令只查看启动参数，不启动硬件：

```bash
ros2 launch factr_leader start_teleop_m6_dual.launch.py --show-args
ros2 launch teleop_bringup factr_skye.launch.py --show-args
```

运行迁入的硬件模拟测试、映射测试和启动配置测试：

```bash
ROS_DOMAIN_ID=189 ROS_LOCALHOST_ONLY=1 colcon test --event-handlers console_direct+
colcon test-result --verbose
```

不要同时在同一测试 domain 上运行其他测试实例。测试注入模拟舵机或只调用 SDK 的纯数据转换，不连接实机。

## 使用与后续开发

- [Device A＋Thor 操作清单](docs/device_a_thor_checklist.md)：四阶段真机基线验收及停止、恢复命令。
- [主臂配置和操作](docs/leader_setup.md)：硬件参数、同步、遥操、停止。
- [架构及接口](docs/architecture.md)：映射执行位置、参数归属和话题。
- [新增机器人](docs/robot_adaptation.md)：千寻、珞石或其他主臂的接入步骤。
- [迁移与验证记录](docs/validation.md)：保留项、删减项和验证边界。

各主臂配置中的数值来自原设备调试，不能视作新设备通用标定。`factr_leader/config/device_a/` 和 `device_b/` 已包含对应实物的完整串口路径及控制参数，随 Git 维护；选择 `leader_device` 即可加载。天机网络地址通过启动参数显式指定。

## 来源和许可证

新编写的项目代码采用 Apache-2.0；复用文件保留各自的版权和许可证声明。模型、原天机驱动与厂商 SDK 的许可说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)，不能用根目录许可证覆盖所有外部资源。
