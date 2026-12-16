# FACTR Operator UI 使用说明

浏览器控制台：双臂遥操 + DAgger（HITL）。CLI 脚本见 [`docs/script/`](script/)。

## 前置

- PC：已编译 `ros2_ws`（含 `factr_operator_ui`、`factr_leader`、`teleop_bringup`、`hitl_dagger` 相关包）
- Thor：`user@6.6.7.101` SSH 密钥；Orin：`nvidia@6.6.7.190` SSH 密钥
- 远端 `~/wbc_ws/x_wbc`（bringup：`pnc_gento_thor` / `pnc_gento_orin`）
- DAgger 另需：远端 `/data/ros2-teleop-gento/ros2_ws` 已编；5090 策略已起（默认 `tcp://192.168.201.253:5557`）
- 时钟同步若需 sudo：`export TELEOP_REMOTE_SUDO_PASSWORD='...'`
- 前端改动：`cd ros2_ws/src/factr_operator_ui/web && npm ci && npm run build`，再 colcon

## 启动 UI

```bash
# 遥操（与 Thor/Orin DDS 同 Domain，常为 0）
./docs/script/start_operator_ui.sh

# DAgger：PC leaders 在 Domain 20，建议 UI 同域以便看 /teleop/state
ROS_DOMAIN_ID=20 ./docs/script/start_operator_ui.sh
```

浏览器：`http://127.0.0.1:8765`

## 遥操会话

THOR/ORIN → 双臂遥操 → 启动会话 →（可选：拖拽 / 回 Home）→（可选关臂）同步 → 开启遥操。

不用拖拽和回 Home 时，流程与原来完全一致（两者是可选步骤，不点不影响任何行为）。

### 拖拽 / 回 Home（从臂数采初始位姿）

仅「双臂遥操」模式、会话 READY 后、遥操未开始（`teleop_state` 为空或 IDLE）时可用。

- **拖拽 / 结束拖拽**（同一按钮）：从臂切 `drag`，把双臂拖到无碰撞位姿；再点结束，切回阻抗。
- **回 Home**（左侧 / 右侧工位 × 上料 / 下料，共 4 个按钮，各对应一组双臂位姿）：确认后双臂以 **8%** 设备关节速度限位（5–10% 可配）走到 Home，夹爪张开，期间可点「取消」或急停。
  若仍在拖拽中，会先自动结束拖拽。到位判据：全部关节误差 ≤ 0.025 rad 并持续 0.5 s；超时则保持当前位置并报错。
- 完成后再「同步」，主臂会自动对齐到 Home 位姿。进入同步/遥操后两个按钮禁用，需先「停止遥操」。
- 拖拽/回 Home 期间「同步」被禁用；bridge 在此期间屏蔽 leader 指令。

**Home 位姿配置**：`ros2_ws/src/followers/wbc_robot_bridge/config/home_pose.yaml`
（单位 deg；`home_poses_deg` 下 4 个预设 `left_load` / `left_unload` / `right_load` / `right_unload`，每个预设含 `left` / `right` 臂各 7 个关节，Joint1..7，Thor/Orin 共用）。
每次点「回 Home」时重新读取，symlink-install 下改完无需重启；超出关节限位会被拒绝。
速度/到位参数在 `config/wbc_robot_bridge.yaml` 的 `home_*`。

bridge 接口：`/follower/drag`（SetBool）、`/follower/go_home_{left,right}_{load,unload}`（Trigger，共 4 个）、`/follower/arm_status`（JSON 状态）。
DAgger 模式暂不支持。

- Thor bringup 会覆盖 `RS485_L=485B` / `RS485_R=485A` 与 body IP `6.6.7.191`
- Orin bringup **不**覆盖 RS485（双侧 485A），body IP `6.6.7.190`

## DAgger 会话

### 单臂 / 双臂（launch `side`）

DAgger **不在 UI 里**开关主臂（无 leader 使能按钮）。单臂采集请在启动 UI **之前**改配置并重启会话：

- 文件：`ros2_ws/src/factr_operator_ui/config/default.yaml`
- 键：`side: dual | left | right`（默认 `dual`）
- Playbook 会把该值传入 `start_dagger_local.sh` 的 `side:=`（仅拉起对应侧 leaders / 资源）

面板只读显示 **当前侧**（来自 snapshot）。改 `side` 后需重新「启动会话」才生效。

### 控制流

THOR/ORIN → DAgger → 启动会话：

1. 远端 pnc bringup  
2. 远端 `hitl_thor.launch`（**不起相机**；相机请按 [Dagger/new_启动文档.md](Dagger/new_启动文档.md) 手起）  
3. 本机 `factr_leader_zmq`

就绪后控制流：

| UI | 状态 |
|----|------|
| 开始推理 | IDLE → AUTONOMOUS |
| 接管并进入遥操 | AUTONOMOUS 下一键：`takeover` → 等 SYNCED → 自动 `enter_teleop`（超时请用手动两步） |
| 接管同步 | → HANDOVER_SYNC |
| 进入遥操 | → HUMAN（需 SYNCED） |
| 交还策略 | → AUTONOMOUS |

交还前 UI 会按 `/skye/handback_status` **软提示**关节偏差（约 10°/关节）；不阻止交还。策略意图弹簧力反馈暂未实现（见 [Dagger/failure_guided_collection.md](Dagger/failure_guided_collection.md)）。

DAgger 干预命令经 SSH 发到远端 `/skye/intervention_cmd`（PC↔Thor 遥操走 ZMQ，不共 Domain）。

## 运控基座生命周期

- **结束会话 / Ctrl+C**：**默认不释放**远端运控基座（停本机 leaders + SSH 日志尾）。迭代遥操更快；191 控制器由唯一 bringup 持有。
- **再次启动**：强制 **singleton**——已有 1 个 `robot_profile` 则只 `/control/recover`；0 个则起一个；>1 个（孤儿）先杀光再起一个。禁止叠开。
- **需要释放 191 时**：UI「重启运控基座」或 `kill_remote_bringup.sh`（换机台 / 长时间离开 / FAULT 清不掉）。

```bash
# 仅杀掉后台运控基座（Thor/Orin）
ROBOT_PROFILE=thor ./docs/script/kill_remote_bringup.sh
ROBOT_PROFILE=orin ./docs/script/kill_remote_bringup.sh

# 杀掉并重新 bringup + recover
ROBOT_PROFILE=thor ./docs/script/restart_remote_bringup.sh

# pkill UI
pgrep -af operator_ui        # 查看 PID（会有 ros2 run 父进程 + 实际进程两个）
pkill -f factr_operator_ui
```

## CLI

```bash
ROBOT_PROFILE=thor TELEOP_REMOTE_SUDO_PASSWORD='1' ./docs/script/quick_start.sh
ROBOT_PROFILE=orin ./docs/script/start_thor_bringup.sh
```
