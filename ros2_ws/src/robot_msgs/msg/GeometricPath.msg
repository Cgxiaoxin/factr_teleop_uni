# Primitive 中的一段几何路径，用于规划单目标到达或多途经点路径。
# 不含执行时间或导数；Planning 负责时间参数化。
# 至少一个点；各点沿用 Primitive 的 joint_names/frame_names。
robot_msgs/GeometricPoint[] points
