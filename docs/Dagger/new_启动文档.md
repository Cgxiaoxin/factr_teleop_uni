# HITL + MPC 现场启动（速查）

三机：`5090` 策略 · `Thor` 运控/相机/推理客户端 · `主臂 PC` FACTR + arbiter。  
**禁止** Thor 再跑 `./run_wired.sh mpc`（会抢 UDP / 第二套 WBC）。  
详细说明见 [运控wbc_hitl.md](./运控wbc_hitl.md)。

**建议顺序：** 5090 → Thor 运控 → Thor 相机 → Thor `policy_mpc_client` → PC A/B。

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

期望：监听 `:5557`（Thor / PC 用 `tcp://192.168.201.253:5557`，按实网 IP 改）。

---

## 1. Thor — 运控基座

```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/x_wbc/bin/activate
source ~/wbc_ws/x_wbc/install/setup.bash

~/wbc_ws/x_wbc/install/wbc_apps/share/wbc_apps/scripts/pnc_gento_thor bringup
```

期望：`/control` **active**；UDP `3720–3724` 仅被 pnc 占用。

---

## 2. Thor — 相机（launch **不会**自动起相机）

另开终端：

```bash
/data/runtime-left-wired/remote_inference_async/ensure_cameras.sh
```

话题（默认）：

- `/head_d435/camera/color/image_raw`
- `/left_wrist_d405/camera/color/image_raw`
- `/right_wrist_d405/camera/color/image_raw`

---

## 3. Thor — 推理客户端 `policy_mpc_client`

工作区：`/data/hitl_policy_mpc_ws`（已同步编译）。**不要**用 `run_wired.sh`。

```bash
source /opt/ros/jazzy/setup.bash
source /data/wbc/install/setup.bash
source /data/hitl_policy_mpc_ws/install/setup.bash

export ROS_DOMAIN_ID=21          # 必须与 PC 一致
export INFERENCE_ENDPOINT=tcp://192.168.201.253:5557

ros2 launch policy_mpc_client policy_mpc_client.launch.py \
  skip_cameras:=false \
  inference_endpoint:=$INFERENCE_ENDPOINT
```

说明：

- `skip_cameras:=false`：真机要图；`true` 仅无图冒烟。
- 订阅 `/skye/control_mode`：仅 `AUTONOMOUS` 时发 `/control/trajectory`。

---

## 4. 主臂 PC

每个终端先：

```bash
conda deactivate
source /opt/ros/humble/setup.bash
source /data/coding/tianji/wbc_python/install/setup.bash   # robot_msgs；路径按本机
source /data/coding/tianji/factr_teleop_uni/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21
```

### 终端 A — leaders + bridge

```bash
export SIDE=dual   # 或 left / right
export TELEOP_REMOTE_SUDO_PASSWORD='1'   # 若 clock-sync 需要

ros2 launch teleop_bringup factr_wbc.launch.py \
  leader_device:=device_a \
  side:=$SIDE \
  connect_on_startup:=true \
  sync_diagnostics:=true \
  hitl_enable:=true
```

期望：remap 到 `/skye/teleop_...`；HITL 下 bridge **不**自动抢 `JOINT_DIRECT`（由 arbiter 切模式）。

### 终端 B — arbiter

```bash
ros2 launch hitl_dagger hitl_dagger.launch.py \
  robot_profile:=thor \
  enable_recorder:=false
```

期望：初始 `AUTONOMOUS`；arbiter 将 WBC 切到 `TRAJECTORY`。  
**不要**起 `pub_dummy_policy_chunk`（MPC 路径不用 `/skye/policy_action`）。

---

## 5. 快速验收

```bash
ros2 topic echo /skye/control_mode
# mode: AUTONOMOUS

ros2 topic hz /control/trajectory
# AUTONOMOUS 应有流；takeover 后应停

# 键盘（若已起 hitl_keyboard）：q 接管 → 等 SYNCED → e 遥操 → w 交还
```

| 动作 | 命令 / 键 | 期望 |
|------|-----------|------|
| 接管同步 | `q` / `takeover` | `HANDOVER_SYNC`；trajectory 停 |
| 进入遥操 | `e` / `enter_teleop` | `HUMAN`；主臂可动从臂 |
| 交还策略 | `w` / `return` | `AUTONOMOUS`；trajectory 恢复 |
