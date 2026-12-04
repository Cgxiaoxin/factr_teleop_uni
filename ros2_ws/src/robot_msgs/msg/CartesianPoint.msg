# 同一时刻多个末端的参考，作为 TrajectoryPoint 的组成部分。
# 全部数组按 Trajectory.frame_names 对齐，参照 Trajectory.header.frame_id。

# 同一时刻的绝对位姿，每个元素对应一个末端；位置 m、四元数 xyzw。
geometry_msgs/Pose[] poses
# 线速度 m/s、角速度 rad/s；可空，提供时与 poses 等长。
geometry_msgs/Twist[] velocities
# 线加速度 m/s^2、角加速度 rad/s^2；可空，提供时与 poses 等长。
geometry_msgs/Accel[] accelerations
