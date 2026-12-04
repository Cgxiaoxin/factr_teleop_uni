# 同一时刻的关节参考，作为 TrajectoryPoint 的组成部分。
# 数组按 Trajectory.joint_names 对齐；空导数数组表示未提供，不表示零边界。

# 旋转关节 rad，移动关节 m；夹爪为归一化开度，0 闭合、1 张开。
float64[] positions
# rad/s 或 m/s；可空，提供时与 positions 等长；夹爪对应槽只能为零。
float64[] velocities
# rad/s^2 或 m/s^2；可空；夹爪槽只能为零。
float64[] accelerations
# 关节力矩/力目标预留（N.m/N）；当前不执行，保持空数组。
float64[] effort
