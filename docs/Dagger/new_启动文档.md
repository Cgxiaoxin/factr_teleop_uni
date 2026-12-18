# HITL + MPC 现场启动（Thor 收拢 / ZMQ 主臂）

三入口：`5090` 策略 · `Thor` 运控+HITL 一键 · `主臂 PC` FACTR+ZMQ。  
跨机 **不再** 依赖 Humble↔Jazzy ROS DDS 做遥操；PC↔Thor 走 ZMQ `:5600`。  
设计：[../superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md](../superpowers/specs/2026-11-30-hitl-thor-zmq-deploy-design.md)

**建议顺序：** 5090 → Thor 运控 →（手动）相机 → Thor `hitl_thor` → PC leaders。

```text
5090:  serve_policy :5557
Thor:  pnc bringup → cameras(手动) → ros2 launch hitl_dagger hitl_thor.launch.py
PC:    ros2 launch teleop_bringup factr_leader_zmq.launch.py thor_zmq:=tcp://<thor>:5600
```

---

## ROS Domain（必读）

| 链路 | 要不要设 Domain |
|------|-----------------|
| PC ↔ Thor 遥操 | **不需要**（走 ZMQ `:5600`，与 Domain 无关） |
| Thor 本机：`pnc` ↔ 相机 ↔ `hitl_thor` | **必须同一 Domain** |

`ensure_cameras.sh` 在未设置时会 **强制 `ROS_DOMAIN_ID=21`**。  
若 pnc / hitl 在默认 Domain（未 export → **0**），相机会落到 21，策略看不到图。

**现场约定（推荐）：** Thor 上三个终端用同一个值，并在起相机前显式写出：

```bash
# 与当前已起来的 pnc 对齐：未 export 时是 0
export ROS_DOMAIN_ID=0
```

若你习惯 wired 的 `21`，则 **pnc / 相机 / hitl 三个终端都要先** `export ROS_DOMAIN_ID=21` 再启动（本机已起来的 pnc 若是 0，不要中途改成 21，除非重启整条链）。

---

## 首次同步 / 编译（Thor）

```bash
cd /data/ros2-teleop-gento
git checkout factr_teleop_gento
git pull --ff-only

source /opt/ros/jazzy/setup.bash
source /data/wbc/install/setup.bash   # robot_msgs；路径按机载
cd ros2_ws
colcon build --symlink-install --packages-up-to \
  teleop_zmq_gateway hitl_dagger policy_mpc_client wbc_robot_bridge teleop_bringup
source install/setup.bash
```

主臂 PC 同样 `git pull` 后：

```bash
cd /data/coding/tianji/factr_teleop_uni/ros2_ws
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc_python/install/setup.bash
colcon build --symlink-install --packages-up-to teleop_zmq_gateway teleop_bringup factr_leader
source install/setup.bash
```

**仅改网关协议/QoS 时（如 mode/status 桥）可只编：**

```bash
# PC 与 Thor 各执行一次，然后重启 hitl_thor / factr_leader_zmq
colcon build --symlink-install --packages-select teleop_zmq_gateway
source install/setup.bash
```

---

## 0. 5090（策略服务）

```bash
cd /mnt/sdb/wzh/workspace

CUDA_VISIBLE_DEVICES=0 \
OPENPI_DATA_HOME=/mnt/sdb/wzh/workspace/.cache/openpi \
PI05_PYTHON=/mnt/sdb/wzh/workspace/models/pi05/openpi/.venv/bin/python \
./scripts/serve_policy.sh pi05_history \
  --checkpoint /mnt/sdb/wzh/outputs/pi05/xialiao_he/mix_unload \
  --pi05-config tianji_pi05_history8_xialiao_he_16d_direct \
  --task "If any non-circular plates are standing upright, first pull them down. Then unload all 10 plates from the dish rack and stack them on the table using the right hand." \
  --bind tcp://0.0.0.0:5557 \
  --fps 30 \
  --warmup
```

期望：监听 `:5557`（Thor 用 `tcp://192.168.201.253:5557`，按实网 IP 改）。

---

## 1. Thor — 运控基座

```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/x_wbc/bin/activate
source ~/wbc_ws/x_wbc/install/setup.bash
# 可选但建议显式：export ROS_DOMAIN_ID=0

~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup
```

期望：`/control` **active**；UDP `3720–3724` **仅**被 pnc 占用（不要另开 `python UI.py` 等占口）。

夹爪绑定（`~/wbc_ws/x_wbc/.../config/robot/gento.yaml`，改 yaml **不用**重编译，重启 pnc 生效）：

- 当前现场：`L: shadow`，`R: dm`（左爪 DM4310 使能未通，只用右爪；复测通过后再改回 `L: dm`）。

---

## 2. Thor — 相机（手动，launch **不**代起）

**必须与 pnc 同 Domain。** 当前 pnc 未设 Domain → 用 `0`：

```bash
export ROS_DOMAIN_ID=0   # 与已启动的 pnc 对齐；勿用脚本默认 21
/data/runtime-left-wired/remote_inference_async/ensure_cameras.sh
```

话题（默认）：`/head_d435/...`、`/left_wrist_d405/...`、`/right_wrist_d405/...`。  
验收（同 Domain 终端）：

```bash
ros2 topic hz /head_d435/camera/color/image_raw
ros2 topic hz /left_wrist_d405/camera/color/image_raw
ros2 topic hz /right_wrist_d405/camera/color/image_raw
```

`hitl_thor` 内 `camera_topic_check` 若缺图只 **WARN**，不 FATAL、不代起相机。停相机：`.../stop_cameras.sh`。

---

## 3. Thor — HITL 一键（arbiter + bridge + policy + ZMQ server）

工作区：`/data/ros2-teleop-gento/ros2_ws`。**不要** `./run_wired.sh mpc`。

```bash
source /opt/ros/jazzy/setup.bash
source /data/wbc/install/setup.bash
source /data/ros2-teleop-gento/ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=0   # 与 pnc + 相机一致
export INFERENCE_ENDPOINT=tcp://192.168.201.253:5557

# 键盘需要 TTY：从 PC 用 ssh -t user@6.6.7.101
ros2 launch hitl_dagger hitl_thor.launch.py \
  inference_endpoint:=$INFERENCE_ENDPOINT \
  zmq_bind:=tcp://0.0.0.0:5600 \
  robot_profile:=thor
# task 默认已是卸盘子长句；覆盖：task:="your prompt"
```

说明：

- 会话默认 `IDLE`（不自动推理）；`i` / `start_policy` → `AUTONOMOUS` 后 arbiter **本机** 切 WBC `TRAJECTORY`
- `policy_mpc_client` 仅 `AUTONOMOUS` 发 `/control/trajectory`；observation 带 `task`（须与 5090/wired 一致）
- ZMQ `:5600` 收 PC 主臂 → `/skye/teleop_*`；回传 `/follower/*/joint_states`
- 键盘（本机 SSH）：`i` 开始推理 → `q` 接管 → 等 SYNCED → `e` 遥操 → `w` 交还
- Orin：`ssh nvidia@6.6.7.100`，`robot_profile:=orin` / `ROBOT_PROFILE=orin`；bringup 同路径 `pnc_gento_orin`；**相机启动暂不加**

---

## 4. 主臂 PC — leaders + ZMQ client

```bash
conda deactivate
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc_python/install/setup.bash
source /data/coding/tianji/factr_teleop_uni/ros2_ws/install/setup.bash

export TELEOP_REMOTE_SUDO_PASSWORD='...'   # 若 clock-sync 需要；推荐改填 operator_ui.local.yaml
# 现场默认只测右臂（左臂不动 / 不接管左）：SIDE=right
# 双臂再: export SIDE=dual
export SIDE=right
# 不必设 ROS_DOMAIN_ID 去对齐 Thor（遥操走 ZMQ；PC launch 自用 Domain 20）

ros2 launch teleop_bringup factr_leader_zmq.launch.py \
  leader_device:=thor \
  side:=$SIDE \
  thor_zmq:=tcp://6.6.7.101:5600
# side:=right → 只起 factr_leader_right + zmq（只订/发右臂）
# side:=dual  → 左右都起；不要查不存在的一侧话题
```

**不要**再起 PC 上的 `factr_wbc.launch.py` + `hitl_dagger.launch.py`（旧跨机 DDS 路径，仅作回退）。

验收隔离（**必须与 launch 同一 Domain**，默认 20）：

```bash
tr '\0' '\n' < /proc/$(pgrep -n -f teleop_zmq_client)/environ | grep -E 'DOMAIN|LOCALHOST|FASTRTPS'
# 期望 ROS_DOMAIN_ID=20、LOCALHOST=1、fastrtps_teleop_localhost.xml

export ROS_DOMAIN_ID=20
export ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix teleop_bringup)/share/teleop_bringup/config/fastrtps_teleop_localhost.xml
ros2 node list
# right-only 期望: teleop_zmq_client, factr_leader_right（没有 factr_leader_left）
ros2 topic info /pc_follower/right/joint_states -v
# Publisher count 期望 1；不要查 /pc_follower/left（right-only 下不存在）
```

### ZMQ 网关桥接内容（`:5600`，`TZG1`）

| 方向 | 通道 | 作用 |
|------|------|------|
| PC → Thor | **CMD** | 主臂关节 / 夹爪 → `/skye/teleop_*` |
| Thor → PC | **STATE** | 从臂 `joint_states` → `/follower/{side}/joint_states` |
| 双向 | **HB** | 链路存活 |
| Thor → PC | **mode switch** | `/mode/switch_sync|teleop|stop` → PC leader 同步状态机 |
| PC → Thor | **teleop/state** | leader 聚合状态 → Thor arbiter 判 `SYNCED` |
| PC → Thor | **sync_progress** | `/leader_arm/{side}/sync_progress` |

**单连接：** Thor 侧 ROUTER 同一时刻只认**一个** DEALER `client_id`。勿在 PC 另开第二个连 `:5600` 的探测/调试进程，否则后连者会挤掉当前会话。

**时钟：** PC `factr_leader_zmq` 启动时会尝试对 Thor 做 clock-sync（`TELEOP_REMOTE_SUDO_PASSWORD`）；线龄与 STATE 丢弃逻辑依赖发送端墙钟 + 本机发布 stamp。

---

## 5. 快速验收

**在 Thor（同 Domain）：**

```bash
ros2 service list | grep switch_control_mode
# 期望: /control/switch_control_mode

ros2 topic echo /skye/control_mode
# mode: AUTONOMOUS

ros2 topic hz /control/trajectory
# AUTONOMOUS 应有流；takeover 后应停
```

| 动作 | 键（Thor SSH） | 期望 |
|------|----------------|------|
| 接管同步 | `q` | `HANDOVER_SYNC`；trajectory 停 |
| 进入遥操 | `e` | `HUMAN`；主臂拖动从臂跟 |
| 交还策略 | `w` | `AUTONOMOUS`；trajectory 恢复 |

**`q` → 同步（ZMQ 路径，勿在 PC 手发 sync）：**

Thor arbiter 在 takeover 后先切 WBC/`hold_current`，等 `JOINT_DIRECT` 成功且 `/follower` 连续新鲜约 0.4s（上限 4s）再发 `/mode/switch_sync`，由网关桥到 PC；**不需要**在 PC 再 `ros2 topic pub /mode/switch_sync`。数秒内 PC leader 应离开 `IDLE`，日志出现 `TELEOP_SYNCING` → `SYNCED`，主臂抬至与从臂对齐。门控超时看 Thor 日志 `sync_start_timeout`（需 `w` 回 AUTONOMOUS 再 `q`）。

**模式切换侧命令（会话默认 `IDLE`，不自动推理）：**

- 「开始推理」→ `AUTONOMOUS`（`start_policy` / `i`）
- 「接管同步」→ `HANDOVER_SYNC`（`takeover` / `q`）
- 「进入遥操」→ `HUMAN`（`enter_teleop` / `e`，需 SYNCED）
- 「交还策略」→ `AUTONOMOUS`（`return` / `w`）

| 操作 | intervention `data` | 键盘 | 目标状态 |
|------|---------------------|------|----------|
| 开始推理 | `start_policy` | `i` | `IDLE` → **AUTONOMOUS** |
| 接管同步 | `takeover` | `q` | `AUTONOMOUS` → **HANDOVER_SYNC** |
| 进入遥操 | `enter_teleop` | `e` | `HANDOVER_SYNC` → **HUMAN** |
| 交还策略 | `return` | `w` | → **AUTONOMOUS** |

```bash
# 远端 Domain 0（Thor/Orin）示例；PC 经 Operator UI 则走 SSH 桥，不必本机同域
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String '{data: start_policy}'
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String '{data: takeover}'
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String '{data: enter_teleop}'
ros2 topic pub --once /skye/intervention_cmd std_msgs/msg/String '{data: return}'
```

```bash
# Thor
ros2 topic echo /skye/control_mode --once    # takeover 后 HANDOVER_SYNC
ros2 topic echo /teleop/state --once         # 应出现 PC leader 状态串

# PC Domain 20（takeover 后数秒内）
# factr_leader_right 日志：TELEOP_SYNCING / SYNCED，不应长期 IDLE
ros2 topic hz /pc_follower/right/joint_states
```

右臂单侧接管时：PC **只**起 `side:=right` 即可；Thor 仍可跑双臂运控，ZMQ client 会丢弃 left STATE，不要求左主臂 SYNCED。

**仍失败时排查：**

| 现象 | 检查 |
|------|------|
| 日志刷屏 `drop stale state` | PC↔Thor 时钟差；确认 gateway 启动 clock-sync；双机已编/重启 `teleop_zmq_gateway` |
| Thor `sync_start_timeout` / PC 仍 `IDLE` | WBC 模式切换后 `/follower` 是否恢复；`w` 后再 `q`；查 `sync_start_*` 参数 |
| PC 一直 `IDLE`、无 `/mode/switch_sync` | 是否第二个 ZMQ client 占用 `client_id`；仅保留一个 `factr_leader_zmq`；或仍在 sync_start_gate 等待 |
| 「缺少新鲜的大臂关节状态」/抬臂中途停 | Domain 20 下查 `/pc_follower/right/joint_states`（pub=1）。勿在 Domain 0 用 Thor 的 `/follower/*` 判断 |
| `Unknown topic /pc_follower/left/...` | 当前是 `side:=right`，没有 left；查 right 或改 `SIDE=dual` |
| `zmq topic backpressure` | 同步进度帧过大或发送拥塞；确认双方 `teleop_zmq_gateway` 已更新（`TOPIC_MAX≥4096`） |

---

## 旧路径（回退）

PC 跑 bridge+arbiter、跨机 DDS：见 [运控wbc_hitl.md](./运控wbc_hitl.md) fallback。新部署优先本页。
