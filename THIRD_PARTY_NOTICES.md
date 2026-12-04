# 来源与许可证说明

本项目从本地 `Skye_ROS_Bridge` 仓库选择性迁移，来源提交：
`8c2bdcf6919e9c33887cf2b496413ac9d2a79371`。原仓库工作区在迁移开始时无未提交修改。

| 内容 | 来源及保留的声明 |
|---|---|
| 主臂控制 | 原 `skye_factr_teleop`，保留 Apache-2.0 LICENSE、文件版权头和包内 THIRD_PARTY_NOTICES |
| FACTR 控制算法来源 | 原包注明 FACTR_Teleop commit `7a07ab3629af03a91c0198df7c44a0082dca77ab`，Copyright (c) 2025 Jason Jingzhou Liu and Yulong Li；Apache-2.0 |
| 抽取的 C++ 映射 | 原 `skye_robot_driver` 中的映射算法；包清单声明 Apache-2.0，原仓库根许可证声明 MIT（Copyright (c) 2026 alex_cg），见 `teleop_mapping/LICENSE.upstream-MIT` |
| 主臂 URDF 与网格 | 原包记录来源为 `m6_isomorphism_description`，来源清单声明 BSD |
| 天机从臂 URDF 与网格 | 原包记录来源为 `marvin_m6_description`，来源清单声明 BSD，作者 jjhu |
| 模型包脚手架 | 原包声明 Apache-2.0；模型资源自身的来源声明独立保留 |
| HITL DAgger | 原 `skye_hitl_dagger`，迁入为 `teleop_hitl/hitl_dagger` |
| WBC 消息包 `robot_msgs` | 2026-12-04 从 Thor 机载工作区 `~/wbc_ws/x_wbc/src/wbc/robot_msgs` 拷入 `ros2_ws/src/robot_msgs`，Apache-2.0；消息/服务定义须与 Thor WBC 侧保持一致，WBC 升级改动消息时需同步更新 |

`factr_teleop_gento` 分支不再包含进程内 Gento SDK 驱动与 `third_party/gento_sdk` 载荷；从臂通过 WBC `robot_msgs` 控制。

FACTR 上游地址由原包记录为 https://github.com/JasonJZLiu/FACTR_Teleop 。本次迁移使用的是本地代码，不声称重新审计了上游最新版本。

模型包原有的 THIRD_PARTY_NOTICES 已分别保留。根目录 Apache-2.0 不替代模型资源的原始条款。安装在系统中的 ROS、Pinocchio、Ruckig、Dynamixel SDK 等依赖不作为本仓库源代码再分发；`robot_msgs` 例外，已随仓库再分发（见上表）。

具体改动和删减范围见 `docs/design/validation.md`。
