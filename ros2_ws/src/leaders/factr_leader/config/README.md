# 主手设备配置

每个目录代表一套实物主手，包含左、右两臂的硬件标定和控制参数。

| 目录 | 设备 | 历史位置 | 常用从臂控制器 |
|---|---|---|---|
| `device_a/` | Device A | `config/` 根目录 | Thor |
| `device_b/` | Device B | `config/orin/` | Orin |

设备身份与从臂控制器独立。Device A 也可以搭配 Orin；切换控制器时仍使用
Device A 的串口、零点、舵机方向、电流上限、补偿和同步控制参数。

主手单独启动使用 `leader_device:=device_a|device_b`，默认 Device A。
组合启动另外使用 `follower_profile:=thor|orin` 选择从臂控制器，
主从映射由 `teleop_bringup/config/factr_skye/` 中的组合文件或显式
`pairing_config` 提供。未提供默认映射的组合需要指定已标定的映射文件。

`left_config/right_config` 可覆盖对应侧的默认主手文件。直接运行驱动且未指定
`config_path` 时，读取 `device_a/grav_comp_m6_{side}.yaml`。

设备文件已包含对应实物的完整 `/dev/serial/by-id/` 串口路径，与控制参数一起
随 Git 维护。选择设备即可加载串口，无需额外的本地配置副本。更换 USB 转串口
适配器后更新对应 `dynamixel_port`；零点与控制参数仍需核对实物。

临时调试可用 `left_config/right_config` 指定自定义文件，`*.local.yaml` 仍被 Git 忽略。
