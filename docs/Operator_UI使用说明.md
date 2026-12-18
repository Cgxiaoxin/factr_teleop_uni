# FACTR Operator UI 使用说明

浏览器控制台：双臂遥操 + DAgger（HITL）。CLI 脚本见 [`docs/script/`](script/)。

## 前置

- PC：已编译 `ros2_ws`（含 `factr_operator_ui`、`factr_leader`、`teleop_bringup`、`hitl_dagger` 相关包）
- Thor：`user@6.6.7.101` SSH 密钥；Orin：`nvidia@6.6.7.100` SSH 密钥
- 远端 `~/wbc_ws/x_wbc`（bringup：`pnc_gento_thor` / `pnc_gento_orin`）
- DAgger 另需：远端 `/data/ros2-teleop-gento/ros2_ws` 已编；5090 策略已起（默认 `tcp://192.168.201.253:5557`）
- 时钟同步需要远端 sudo 密码：见下文「远端 sudo 密码与自动对时」
- 前端改动：`cd ros2_ws/src/factr_operator_ui/web && npm ci && npm run build`，再 colcon

## 启动 UI

```bash
# 首次（每台 PC 一次）：生成本机 operator_ui.local.yaml，并填入 Thor / Orin 的 sudo 密码
# 文件位置 ros2_ws/src/factr_operator_ui/config/operator_ui.local.yaml（gitignore，不提交）
./docs/script/init_operator_ui_local.sh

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

## 远端 sudo 密码与自动对时

从臂 `/joint_states` 的时间戳来自 Thor/Orin 的时钟。主臂在以下情况会拒收从臂状态并自动停止（`config/{thor,orin}/grav_comp_m6_*.yaml` 的 `runtime`）：超过 `state_timeout` = 2.5 s 没收到新反馈；时间戳过期超过 2.5 s；时间戳超前本机超过 `future_tolerance` = 2.5 s。所以**每次启动会话都会自动对时**：
- 「运控基座」日志：`start_thor_bringup.sh` 先测偏差，超过 0.15 s 就用 sudo 修正远端时钟，并且每次都校验一遍 sudo 密码；
- 「本机 Teleop」日志：launch 内再测一次（通常直接显示 `OK`）。

密码统一放在 `default.yaml` 的 `sudo_passwords.{thor,orin}` 字段，**仓库里保持为空**。各机器把真实密码写进同目录的 `operator_ui.local.yaml`（已 gitignore）：

```bash
./docs/script/init_operator_ui_local.sh   # 输入时不回显；回车保留原值；文件权限 600；可重复运行来修改
```

也可以手动复制 `operator_ui.local.yaml.example`，改名为 `operator_ui.local.yaml` 后填写。

UI 和 CLI 脚本（`docs/script/lib/env.sh`）都读这个文件。优先级：`TELEOP_REMOTE_SUDO_PASSWORD` > `THOR_SUDO_PASSWORD` / `ORIN_SUDO_PASSWORD` > `operator_ui.local.yaml` > `default.yaml`。

日志中的 `[clock-sync]` 提示：

| 日志 | 含义 |
|------|------|
| `OK: \|skew\|=...` / `sudo OK (orin)` | 已对齐，密码可用 |
| `orin 未配置 sudo 密码，无法对时` | 字段为空，且远端没有配 NOPASSWD |
| `orin sudo 密码错误，无法对时` | 密码不对 |
| `后果: ... 主臂将拒收从臂状态` | 偏差超出主臂容差：UI 仍可能显示 READY，但小臂同步会被拒绝，遥操会立即停止 |
| `后果: ... 仍在主臂容差内` | 可以继续遥操，但网络抖动的余量变小了 |

对时失败**不会**阻断启动（只告警）。bridge / WBC / 拖拽 / 回 Home 不依赖跨机时间戳，仍然可用。

## 会话诊断日志

每次会话（包括预检失败）落盘一个目录：`~/.factr_teleop/logs/<YYYYmmdd-HHMMSS>_<profile>_<mode>/`。

| 文件 | 内容 |
|------|------|
| `events.jsonl` | 状态流转（READY / DEGRADED / FAILED 等）、UI 命令及结果、停止原因、从臂反馈中断（`feedback_gap` / `feedback_stalled`）、stamp 偏差（`stamp_skew`）、pnc 拉取记录 |
| `thor_bringup.log` / `teleop.log` / … | 各 step 输出过滤后的版本：前 40 行，加上 WARN / ERROR / fault / `[clock-sync]` / `[remote]` / `leader stop` 及其前 5 行上下文；连续重复行合并计数；每个文件上限 5 MB |
| `<profile>_pnc_excerpt.log` | 远端 `~/.cache/factr_teleop/pnc_bringup_<profile>.log` 在**本次会话期间新增**的部分，过滤 `ERROR\|WARN\|故障\|failed\|died\|fault` 并合并重复 |
| `<profile>_pnc_raw.log` | 同一段增量的原文（增量 ≤ 1 MB 时才保存） |
| `summary.json` | 时长、结束状态、停止原因、各 step 的告警/错误计数、反馈最大中断和最大偏差、最后 20 条错误 |

- pnc 增量拉取：会话开始时记录远端日志的字节偏移；会话结束时，或出现 DEGRADED / step 超时（每 30 s 最多一次）时，只拉取偏移之后的字节。拉取在后台进行，不阻塞「结束会话」。
- 主臂自动停止时会打印 `leader stop (mode=...): follower state expired (recv_age=... stamp_age=...)`，从而能区分是反馈超时还是时钟偏差。
- 容量：总量 ≤ 200 MB，最多 300 个会话，保留 30 天；UI 启动和每次开新会话时删除最旧的。参数在 `default.yaml` 的 `session_logs` 段。

排查断连可以先看 `summary.json` 的 `end_state` / `last_errors`，再顺着 `events.jsonl` 的时间点对照 `*_pnc_excerpt.log`。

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
ROBOT_PROFILE=thor ./docs/script/quick_start.sh
ROBOT_PROFILE=orin ./docs/script/start_thor_bringup.sh
```
