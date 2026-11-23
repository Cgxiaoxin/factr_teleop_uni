# 主臂配置和使用

真机遥操启动步骤见 [运控wbc_teleop.md](运控wbc_teleop.md)（双臂速查：[运控wbc_teleop_dual.md](运控wbc_teleop_dual.md)）。  
旧 SDK 直连清单已归档为 [design/device_a_thor_checklist_sdk.md](design/device_a_thor_checklist_sdk.md)。

## 硬件与配置文件

硬件沿用原 M6 主臂：ID 1–7 为臂关节，ID 8 为夹爪；Dynamixel 总线、型号、方向、偏移、限位和补偿值均在主臂 YAML 中。

主臂配置按实物设备放在 `factr_leader/config/device_a/` 和 `device_b/`，每套各含左右臂 YAML。Device A 常搭配 Thor 控制器，Device B 常搭配 Orin 控制器；这些搭配不限制主手设备的选择。

每份设备 YAML 已包含实机的完整 `/dev/serial/by-id/` 串口路径和控制参数，随 Git 维护。选择 `leader_device` 即可加载对应左右串口，无需额外的本地副本。更换 USB 转串口适配器时，更新对应 `dynamixel_port`。不要将同一设备的调试增益、电流上限和零位直接套用到另一台主臂。

组合映射在 `teleop_bringup/config/factr_wbc/{device}_wbc_thor.yaml`；可用 `pairing_config` 覆盖。从臂状态超时见各侧 `grav_comp_m6_*.yaml` 的 `runtime.state_timeout`（当前约 1.5s）。

主臂夹爪限位在 YAML `controller.limit_barrier_control.gripper.limit_min/max`（例如 Device A left：`[-0.0175, 0.52517]`）。同步前夹爪读数必须落在此区间，否则 `sync_preflight` 报 `gripper(ID8) ... outside configured safe bounds`——这是**主臂 Dynamixel**，不是从臂 Robotiq。

## 检查和标定

1. 核实左右串口、舵机型号和 ID，使用 `factr_readonly_check` 查看状态。
2. 核实 `joint_offsets` 和 `joint_signs`，按物理舵机顺序设置电流上限。
3. 核实主臂 URDF、关节限位及夹爪范围，再分别验证补偿和低电流行为。
4. 填写八轴 Ruckig 速度、加速度和 jerk 上限。两套模板都已有原设备的轨迹上限；缺少任一必填值时会拒绝遥操启动。
5. 使用 `factr_sync_trial` 的离线预览和同步诊断检查目标；它也有会发送运动请求的子命令，运行前查看 `--help`。

现有 gravity/limit/friction 专用 launch 及控制核心中的受限测试模式保留。

## 单独启动主臂

```bash
ros2 launch factr_leader start_teleop_m6_left.launch.py \
  leader_device:=device_a
```

临时调试时，仍可通过 `left_config:=/absolute/path/left.local.yaml` 或 `right_config` 覆盖对应侧的设备配置；`*.local.yaml` 被 Git 忽略。

单独启动仍使用 `/follower/left/joint_states` 与 `/leader/left/command` 等通用话题。没有有效反馈时不接受从臂同步。运行和诊断接口见 [architecture.md](architecture.md)。

## 同步命令反馈（Bash hook）

`source install/setup.bash` 后，对 `/mode/switch_sync` 的 `ros2 topic pub` 会附带同步进度显示。`export SIDE=left|right|dual` 只影响监视哪一侧；mode 话题仍广播给所有已启动主臂。绕过包装：`command ros2 ...`。
