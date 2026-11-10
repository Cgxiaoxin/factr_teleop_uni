# 主臂配置和使用

Device A＋Thor 的现场操作顺序见[Device A＋Thor 操作清单](device_a_thor_checklist.md)。

硬件沿用原 M6 主臂：ID 1–7 为臂关节，ID 8 为夹爪；Dynamixel 总线、型号、方向、偏移、限位和补偿值均在主臂 YAML 中。

主臂配置按实物设备放在 `factr_leader/config/device_a/` 和 `device_b/`，每套各含左右臂 YAML。Device A 常搭配 Thor 控制器，Device B 常搭配 Orin 控制器；这些搭配不限制主手设备的选择。

每份设备 YAML 已包含实机的完整 `/dev/serial/by-id/` 串口路径和控制参数，随 Git 维护。选择 `leader_device` 即可加载对应左右串口，无需额外的本地副本。更换 USB 转串口适配器时，更新对应 `dynamixel_port`。不要将同一设备的调试增益、电流上限和零位直接套用到另一台主臂。

## 检查和标定

1. 核实左右串口、舵机型号和 ID，使用 `factr_readonly_check` 查看状态。
2. 核实 `joint_offsets` 和 `joint_signs`，按物理舵机顺序设置电流上限。
3. 核实主臂 URDF、关节限位及夹爪范围，再分别验证补偿和低电流行为。
4. 填写八轴 Ruckig 速度、加速度和 jerk 上限。两套模板都已有原设备的轨迹上限；缺少任一必填值时会拒绝遥操启动。
5. 使用 `factr_sync_trial` 的离线预览和同步诊断检查目标；它也有会发送运动请求的子命令，运行前查看 `--help`。

现有 gravity/limit/friction 专用 launch 及控制核心中的受限测试模式保留。历史自动化清单、试验记录和专项记录器未迁入；新项目不沿用原项目的验收通过声明。

## 组合启动

先构建并 source 工作空间。在操作环境就绪后，用真实 IP 和已标定的 YAML 启动：

```bash
ros2 launch teleop_bringup factr_skye.launch.py \
  leader_device:=device_a \
  follower_profile:=thor \
  side:=dual \
  robot_ip:=ROBOT_IP \
  connect_on_startup:=true
```

将 `ROBOT_IP` 替换为实际 IPv4 地址。`side` 只选择主臂节点；天机 SDK 驱动仍管理两条从臂。`connect_on_startup=false` 仅禁止从臂连接，主臂仍会打开串口，不能把它当成仿真开关。

Device B＋Orin 使用 `leader_device:=device_b follower_profile:=orin`，自动加载 Device B 的左右主臂配置。

Device A＋Orin 保留 Device A 的主臂参数，另行提供这对设备的映射文件：

```bash
ros2 launch teleop_bringup factr_skye.launch.py \
  leader_device:=device_a \
  follower_profile:=orin \
  side:=dual \
  pairing_config:=/absolute/path/device_a_skye_orin.yaml \
  robot_ip:=ROBOT_IP \
  connect_on_startup:=true
```

上面的映射路径需要替换为实际完成标定的文件。仓库目前只提供
`device_a_skye_thor.yaml`、`device_b_skye_orin.yaml` 两份组合映射。
显式 `pairing_config` 优先，否则按设备组合查找默认文件；缺少映射时拒绝启动。
旧组合参数 `hardware_profile` 和旧主臂参数 `robot_profile` 不再使用。

在发命令的 Bash 终端中，`source install/setup.bash` 会自动加载同步反馈
包装函数，无需额外 source 脚本。设置与 launch 一致的侧别：

```bash
export SIDE=dual  # 单侧启动时改为 left 或 right
```

模式请求沿用原流程：

```bash
ros2 topic pub --once /mode/switch_sync std_msgs/msg/String '{data: switch_sync}'
# 确认两侧都完成同步并稳定保持，再请求遥操。
ros2 topic pub --once /mode/switch_teleop std_msgs/msg/String '{data: switch_teleop}'
ros2 topic pub --once /mode/switch_stop std_msgs/msg/String '{data: switch_stop}'
```

同步命令会在当前终端持续显示预检查、逐轴位置/速度超限详情、达标轴数、
连续稳定时间和最终结果。双臂模式等待左右两侧都返回结果；全部 `SYNCED`
后退出码为 0，失败、停止或超时为非零。Ctrl+C 仅退出显示，不停止主臂；
停止仍发送 `/mode/switch_stop`。未找到所选侧反馈发布者时不会发送同步请求。
`SIDE` 只选择监听侧别，`/mode/switch_sync` 仍会广播给所有已启动的主臂节点。
其他 `ros2` 命令保持原行为。需要绕过包装函数时可使用 `command ros2 ...`，
此时同步命令只有原生发布输出。更新后需重新构建 `factr_leader` 并重新
source `install/setup.bash`，已有终端才会加载新的 hook。

`/mode/switch_stop` 停主臂，从臂沿用超时保持。需要直接停止从臂时，调用并检查服务响应：

```bash
ros2 service call /follower/stop_motion std_srvs/srv/Trigger '{}'
```

它会退出从臂控制模式，恢复不是只重发遥操请求，需要先通过 `/follower/set_mode` 恢复相应控制模式，并重新完成同步流程。

## 单独启动主臂

```bash
ros2 launch factr_leader start_teleop_m6_left.launch.py \
  leader_device:=device_a
```

临时调试时，仍可通过 `left_config:=/absolute/path/left.local.yaml` 或 `right_config` 覆盖对应侧的设备配置；`*.local.yaml` 被 Git 忽略。

单独启动仍使用 `/follower/left/joint_states` 与 `/leader/left/command` 等通用话题，不连接某个品牌的 SDK。没有有效反馈时不接受从臂同步。运行和诊断接口见 architecture.md。
