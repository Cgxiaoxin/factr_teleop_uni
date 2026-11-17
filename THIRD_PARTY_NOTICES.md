# 来源与许可证说明

本项目从本地 `Skye_ROS_Bridge` 仓库选择性迁移，来源提交：
`8c2bdcf6919e9c33887cf2b496413ac9d2a79371`。原仓库工作区在迁移开始时无未提交修改。

| 内容 | 来源及保留的声明 |
|---|---|
| 主臂控制 | 原 `skye_factr_teleop`，保留 Apache-2.0 LICENSE、文件版权头和包内 THIRD_PARTY_NOTICES |
| FACTR 控制算法来源 | 原包注明 FACTR_Teleop commit `7a07ab3629af03a91c0198df7c44a0082dca77ab`，Copyright (c) 2025 Jason Jingzhou Liu and Yulong Li；Apache-2.0 |
| 天机驱动和抽取的 C++ 映射 | 原 `skye_robot_driver`；包清单声明 Apache-2.0，原仓库根许可证声明 MIT（Copyright (c) 2026 alex_cg），两份声明均保留，未自行消除上游声明差异 |
| 主臂 URDF 与网格 | 原包记录来源为 `m6_isomorphism_description`，来源清单声明 BSD |
| 天机从臂 URDF 与网格 | 原包记录来源为 `marvin_m6_description`，来源清单声明 BSD，作者 jjhu |
| 模型包脚手架 | 原包声明 Apache-2.0；模型资源自身的来源声明独立保留 |
| Gento SDK | 外部厂商依赖，未找到明确再分发授权；头文件和二进制库仅本地复制，Git 忽略 |

FACTR 上游地址由原包记录为 https://github.com/JasonJZLiu/FACTR_Teleop 。本次迁移使用的是本地代码，不声称重新审计了上游最新版本。

模型包原有的 THIRD_PARTY_NOTICES 已分别保留，并注明拆分后的资源范围。收到的材料仅包含来源清单中的 BSD 声明，未附模型原始 BSD 许可证全文；根目录 Apache-2.0 不替代模型资源的原始条款，公开发布前应补核其原始授权材料。

原仓库 MIT 许可证全文及版权声明分别保留在 [teleop_mapping/LICENSE.upstream-MIT](ros2_ws/src/teleop_mapping/LICENSE.upstream-MIT) 和 [skye_robot_driver/LICENSE.upstream-MIT](ros2_ws/src/followers/skye_robot_driver/LICENSE.upstream-MIT) 中。新编写的组合启动、Python 同步转换及文档采用 Apache-2.0。安装在系统中的 ROS、Pinocchio、Ruckig、Dynamixel SDK 等依赖不作为本仓库源代码再分发。

具体改动和删减范围见 `docs/design/validation.md`。
