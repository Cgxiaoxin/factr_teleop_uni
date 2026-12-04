# 规划请求：给出无时间几何目标/路径，由 Planning 生成可执行轨迹。
# 单点到达与多路径点规划均使用本类型；不用于直接发送定时控制参考。

# 已实现 joint_path（关节路径）、cartesian_path（末端路径，可带关节构型引导）。
string task_type
# 速度倍率 (0,1]；1 为配置速度。必须显式填写，默认 0 非法。
float64 speed_scale

# poses 的参照坐标系；关节路径留空，末端路径可选整机/左右臂基座或虚拟 arm_base，名称见 README.md。
string frame_id
# GeometricPoint.joint_positions 的名称顺序。
string[] joint_names
# GeometricPoint.poses 的末端名称顺序，例如 tcp_R。
string[] frame_names
# 各路径段至少一个点；一个 GeometricPoint 只表示一个几何构型。
robot_msgs/GeometricPath[] paths

# 离散模式调度预留（如接触切换）；当前不执行，保持空数组。
robot_msgs/ModeSchedule[<=1] mode_schedule
