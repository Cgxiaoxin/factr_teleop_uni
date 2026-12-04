# 轨迹中同一时刻的关节、末端、力与离散模式数据。

# 相对约定原点的预计到达时间增量，例如 0.1 s。
# 默认相对 header.stamp；接收方使用 receipt 配置时，相对本条消息接收时刻。
# PLANNING/INFERENCE 必须提供且递增；TELEOP 不依赖此字段，留空。
builtin_interfaces/Duration[<=1] time_from_start

# 该时刻的关节值，按 Trajectory.joint_names 对齐。
robot_msgs/JointPoint joint_point

# 该时刻的多个末端值，按 Trajectory.frame_names 对齐。
robot_msgs/CartesianPoint cartesian_point
# 同时刻末端力/力矩预留，按 frame_names 对齐；当前非空会拒绝执行。
geometry_msgs/Wrench[] wrenches

# 接触等离散模式预留，[] 为未给定；当前非空会拒绝执行。
uint32[<=1] mode
