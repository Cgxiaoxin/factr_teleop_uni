# FACTR Operator UI 使用说明

浏览器控制台，封装 Thor bringup + 本机 `factr_wbc` 会话；支持同步 / 遥操 / 关单侧小臂 / 急停 / 结束会话。  
CLI 快速启动（不含 sync/teleop）见 [`docs/script/`](script/)。

## 前置

- PC：已编译 `ros2_ws`（含 `factr_operator_ui`、`factr_leader`、`teleop_bringup`、`wbc_robot_bridge`）
- Thor：`user@6.6.7.101` **SSH 密钥**可达（BatchMode）；远端 `~/wbc_ws/x_wbc` 与 `~/venvs/x_wbc` 可用
- 时钟同步若需 sudo：`export TELEOP_REMOTE_SUDO_PASSWORD='...'`
- 前端改动后需：`cd ros2_ws/src/factr_operator_ui/web && npm ci && npm run build`，再 `colcon build --packages-select factr_operator_ui`

## 启动 UI

```bash
# 仓库根目录
./docs/script/start_operator_ui.sh
```

浏览器打开 `http://127.0.0.1:8765`（可用 Chrome `--app=` 减少误关）。

## 会话流程

1. 顶栏机台 **THOR** → **启动会话**
2. 预检：清理残留进程 → ping → SSH → 检查本地脚本
3. Step1：SSH 前台跑 `pnc_gento_thor bringup`（健康：`/joint_states` 新鲜）
4. Step2：本机 `factr_wbc.launch`（健康：`/teleop/state` + 关节反馈）
5. （可选）**关左臂 / 关右臂**（软门控，托住小臂）→ **同步** → **开启遥操**
6. **停止遥操** → **结束会话**（会 SIGTERM SSH bringup + 本机 launch）

急停调用 `/follower/emergency_stop`，**不结束会话**。

## CLI 快速启动（不含 sync/teleop）

```bash
# 仓库根：Thor bringup 后台 + 本机 launch 前台；Ctrl+C 停两侧
TELEOP_REMOTE_SUDO_PASSWORD='1' ./docs/script/quick_start.sh

# 或分步
./docs/script/start_thor_bringup.sh          # 终端 A
./docs/script/start_teleop_local.sh          # 终端 B
```

手切同步 / 遥操仍按 [运控wbc_teleop_dual.md](运控wbc_teleop_dual.md)。

## 关左/右臂

发 `/mode/{left|right}/leader_gate`（`off`/`on`）。关侧忽略全局 sync/teleop、卸力矩、静默控制发布。进入 `TELEOP_SYNCING`/`SYNCED`/`TELEOP` 后按钮锁定；结束会话复位。

## leader gate 单测（可选）

```bash
cd ros2_ws/src/leaders/factr_leader
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=".:test:$PYTHONPATH" \
  /usr/bin/python3.10 -m pytest test/test_ros_driver.py -k leader_gate -q
```
