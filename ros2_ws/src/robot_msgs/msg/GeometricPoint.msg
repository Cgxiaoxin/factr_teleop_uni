# 一个无时间的几何路径点，包含该点各关节与末端的数据。
# joint_path 使用 joint_positions；cartesian_path 使用 poses，
# 并可同时提供 joint_positions 引导冗余构型。

# 按 Primitive.joint_names 对齐；旋转关节 rad，移动关节 m。
float64[] joint_positions
# 按 Primitive.frame_names 对齐，参照 Primitive.frame_id；位置 m，四元数 xyzw。
geometry_msgs/Pose[] poses
