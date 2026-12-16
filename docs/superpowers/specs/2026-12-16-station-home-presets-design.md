# 工位 Home 预设（左/右工位 × 上料/下料）设计

## 需求
双臂从臂有 **左 / 右两个工位**，每个工位有 **上料 / 下料** 两组 Home 位姿；每组位姿均为 **左臂 + 右臂** 的 7 关节角（deg）。共 4 个预设：

| 预设 | 服务 | UI 命令 |
|---|---|---|
| `left_load`    | `/follower/go_home_left_load`    | `go_home_left_load` |
| `left_unload`  | `/follower/go_home_left_unload`  | `go_home_left_unload` |
| `right_load`   | `/follower/go_home_right_load`   | `go_home_right_load` |
| `right_unload` | `/follower/go_home_right_unload` | `go_home_right_unload` |

替换上一版的 `go_home_left` / `go_home_right`（`left_home` / `right_home`），不保留兼容。

## 设计
- **配置**：`wbc_robot_bridge/config/home_pose.yaml` → `home_poses_deg.<preset>.{left,right}`，每次回 Home 重读。
- **bridge**：`HOME_PRESETS` 表（预设 → 服务名、UI 文案）驱动服务注册；状态 JSON `home_preset` 为预设名；关节限位检查、速度规划沿用。
- **UI 后端**：4 个命令加入白名单/`_ARM_OPS`/`_TELEOP_OPS`，分发为 Trigger。互锁规则不变（遥操中禁用、忙时禁用、DAgger 模式禁用）。
- **UI 前端**（沿用现有浅色工业风，`btn-neutral`/`btn-amber`）：
  - 「拖拽」独占一行；其下「回 Home」小标题，分「左侧工位 / 右侧工位」两组，每组「上料 Home」「下料 Home」。
  - 回 Home 运行中：当前按钮变琥珀色「取消」，其余禁用；进度条 + 状态行「回左侧 · 上料 Home 中 42% · 剩余约 3s」。
  - 确认框写明目标预设。

## 测试
位姿加载（4 预设、缺失报错）、bridge 各预设用各自位姿与 `home_preset`、命令白名单与互锁、随仓库 yaml 4 预设合法。

## 任务
1. bridge + yaml + 测试
2. UI 后端 + 测试
3. UI 前端 + dist 重建
4. 文档
