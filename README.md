# FACTR Teleop Uni

基于 FACTR 控制思路的独立 ROS 2 遥操作项目。将主臂、从臂 bridge、运动映射和组合启动分开，便于后续接入不同机器人。本项目不是 FACTR 上游官方仓库。

当前分支 `factr_teleop_gento`：FACTR M6 主臂 + **WBC 运控基座**（`wbc_robot_bridge` 对接 Thor 上 C++ `/control`）。直连 Gento SDK 的 `skye_robot_driver` 已从此分支移除（仍可在 `Skye_ROS_Bridge` / 历史提交中找到）。可选 HITL DAgger 见 `teleop_hitl/hitl_dagger`。文档索引见 [docs/](docs/README.md)。

真机最短路径：[双臂速查](docs/运控wbc_teleop_dual.md) · [完整启动](docs/运控wbc_teleop.md)。现场**不必**再设 `ROS_DOMAIN_ID`。

## 目录

```text
docs/                               日常使用文档（索引见 docs/README.md）
docs/Dagger/                        HITL DAgger 启动（WBC 路径）
docs/design/                        迁移记录、Dagger 迁入状态等
ros2_ws/src/
  leaders/factr_leader/              主臂控制、标定检查和诊断
  leaders/factr_leader_description/  主臂模型
  followers/wbc_robot_bridge/        WBC /control 从臂 bridge
  followers/skye_robot_description/  从臂 URDF/网格（模型资源，无 SDK）
  teleop_hitl/hitl_dagger/           HITL DAgger 仲裁（可选）
  teleop_mapping/                    独立映射库，含 C++ 和 Python 接口
  teleop_bringup/                    组合配置与 factr_wbc 启动
```

`leaders`、`followers`、`teleop_hitl` 是分组目录；其下带 `package.xml` 的目录才是 ROS 功能包。

日常最小集合：`factr_leader*` + `wbc_robot_bridge` + `teleop_mapping` + `teleop_bringup`（外加已 source 的 WBC `robot_msgs`）。

## 环境与构建

基线：Ubuntu 22.04、ROS 2 Humble、Python 3.10。需要 rclpy/rclcpp、launch_ros、ament、NumPy、PyYAML、Pinocchio、Ruckig、Dynamixel SDK，以及 WBC 工作区中的 `robot_msgs`。

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 查看入口与测试

```bash
ros2 launch factr_leader start_teleop_m6_dual.launch.py --show-args
ros2 launch teleop_bringup factr_wbc.launch.py --show-args
```

```bash
# 仅离线测试隔离用；现场遥操不要设 Domain
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=189 colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## 使用与后续开发

- [文档索引](docs/README.md)
- [双臂速查](docs/运控wbc_teleop_dual.md) · [真机启动](docs/运控wbc_teleop.md)
- [C++ 运控导览](docs/C++/README.md) · [ROS 接口清单](docs/C++/ros2_node.md)
- [主臂配置](docs/leader_setup.md) · [架构接口](docs/architecture.md) · [新增机器人](docs/robot_adaptation.md)
- HITL DAgger：[启动](docs/Dagger/运控wbc_hitl.md) · [迁入状态](docs/design/dagger_port.md)
- 设计类：[迁移验证](docs/design/validation.md)

各主臂配置中的数值来自原设备调试；`factr_leader/config/device_a|device_b` 含实机串口。从臂由 Thor 上常驻 WBC C++ PNC（`pnc_gento_thor`）控制，本仓不再直连控制器 SDK。

## 来源和许可证

新编写代码采用 Apache-2.0；复用文件保留各自声明。模型等说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
