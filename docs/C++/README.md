# x_wbc 工作区导览

**结论：这是 C++ 运控基座（Control / Hardware），上层 Task / Planning / Apps 仍为 Python。**

当前源码仓分支：`src/wbc` → `dev_2611`。  
Python 旧版运控仅作对照，位于 `src/wbc/wbc_test/reference_python/`，不参与生产启动。

---

## 1. 一句话架构

```text
外部（遥操 / 推理 / 任务）
        │
        ▼
  Apps（Python 启动与装配）
        │
   ┌────┴────┐
   ▼         ▼
Task      Planning          ← Python，独立进程
(可选)       │
             ▼
         Control            ← C++（control_node）
             │
         Hardware           ← C++（SDK / 夹爪）
             │
           机器人（Gento / Rokae / Shadow）
```

| 层级       | 包                           | 语言             | 角色                           |
| -------- | --------------------------- | -------------- | ---------------------------- |
| 启动与配置    | `wbc_apps`                  | Python         | launch、机型脚本、参数、面板            |
| 业务任务     | `wbc_task`                  | Python         | Skill / 行为树 / PP / Sequence  |
| 运动规划     | `wbc_planning`              | Python         | MTC / Planner → Plan         |
| **运控核心** | `wbc_control`               | **C++**        | MRT / OTG / IK / MPC / 低高频执行 |
| **设备层**  | `wbc_hardware`              | **C++**        | 本体与夹爪 SDK 适配                 |
| 模型       | `robot_models`              | C++ + pybind   | URDF / FK / IK               |
| 共享类型     | `wbc_interfaces`            | C++ + Python   | Plan / Primitive / 交接对象      |
| ROS 接口   | `robot_msgs`                | msg/srv/action | 对外协议                         |
| 原生依赖     | `robot_vendor`（`external/`） | CMake          | Placo / Ruckig / QP / MPC 等  |

Control 周期**不回调 Python**；生产入口是 `wbc_control/control_node`（本机已安装为 aarch64 ELF）。

---

## 2. 目录怎么看

```text
x_wbc/                          ← colcon 工作区（本 README）
├── src/
│   ├── wbc/                    ← 主 Git 仓（运控源码 + 文档）
│   │   ├── wbc_control/        ← C++ 运控
│   │   ├── wbc_hardware/       ← C++ 硬件
│   │   ├── robot_models/
│   │   ├── wbc_interfaces/
│   │   ├── wbc_planning/       ← Python 规划
│   │   ├── wbc_task/           ← Python 任务
│   │   ├── wbc_apps/           ← Python 启动/配置
│   │   ├── robot_msgs/
│   │   ├── external/           ← robot_vendor 原生依赖
│   │   ├── wbc_docs/           ← 正式文档（优先阅读）
│   │   └── wbc_test/           ← 跨包测试 + reference_python
│   └── third_party/            ← SDK / URDF（独立仓）
├── build/  install/  log/      ← colcon 产物
```

如何区分 Python / C++ 包：看 `package.xml` 的 `<build_type>`。

- `ament_cmake` → C++（或接口包）：`wbc_control`、`wbc_hardware`、`robot_models`、`wbc_interfaces`、`robot_msgs`、`robot_vendor`
- `ament_python` → Python：`wbc_apps`、`wbc_planning`、`wbc_task`

---

## 3. 快速启动（已构建时）

```bash
source /opt/ros/jazzy/setup.bash          # 22.04 则用 humble
source ~/venvs/x_wbc/bin/activate
source ~/wbc_ws/x_wbc/install/setup.bash

# Shadow 无实机冒烟
~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_shadow bringup

# Gento Thor 实机
~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup

# 启动 pannel 控制台
~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor panel
# 同时启动 pnc 和 pannel
~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup operator_panel:=true

# 检查 Control / Planning 生命周期
ros2 lifecycle get /control
ros2 lifecycle get /planning
```

同目录还有：`pnc_gento_orin`、`pnc_rokae`。需要重编时：

```bash
cd ~/wbc_ws/x_wbc
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

---

## 4. 推荐阅读顺序

| 目的 | 文档 |
|---|---|
| 总览与文档索引 | [`src/wbc/wbc_docs/README.md`](src/wbc/wbc_docs/README.md) |
| 模块边界 / 语言分工 | [`src/wbc/wbc_docs/ARCHITECTURE.md`](src/wbc/wbc_docs/ARCHITECTURE.md) §1.5 |
| 部署与依赖 | [`src/wbc/wbc_docs/DEPLOYMENT.md`](src/wbc/wbc_docs/DEPLOYMENT.md) |
| ROS 接口怎么调 | [`src/wbc/robot_msgs/README.md`](src/wbc/robot_msgs/README.md) |
| 沿请求追代码 | [`src/wbc/wbc_docs/WALKTHROUGH.md`](src/wbc/wbc_docs/WALKTHROUGH.md) |
| C++ 迁移验收 | [`src/wbc/wbc_docs/DESIGN.md`](src/wbc/wbc_docs/DESIGN.md) §14 |
| 测试入口 | [`src/wbc/wbc_test/README.md`](src/wbc/wbc_test/README.md) |

---

## 5. 机型与配置入口

| 机型 | 配置 | 启动脚本 |
|---|---|---|
| Gento | `wbc_apps/config/robot/gento.yaml` | `pnc_gento_thor` / `pnc_gento_orin` |
| Rokae (xCore) | `wbc_apps/config/robot/xcore.yaml` | `pnc_rokae` |
| Shadow（假机） | `wbc_apps/config/robot/shadow.yaml` | `pnc_shadow` |

---

## 6. 和「纯 Python 运控」的关系

| 项目 | 说明 |
|---|---|
| 生产运控 | **C++**（`control_node` + `libwbc_control.so` / `libwbc_hardware.so`） |
| 上层编排 | Python（Task / Planning / Apps） |
| 旧 Python Control/Hardware | 仅在 `wbc_test/reference_python/`，用于数值对照与迁移验收 |
| 迁移基线提交 | `b98d5fc`（见 DESIGN §14） |

若你在找「整条链路都是 Python 的运控基座」，那是迁移前基线；**当前工作区跑的是 C++ Control 版本**。
