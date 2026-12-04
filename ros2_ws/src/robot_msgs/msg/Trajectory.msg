# 统一控制参考：用于 control/trajectory 的滚动输入，或 ControlAction 的有限执行。
# 可包含关节、末端及夹爪；一个 points 元素对应一个时刻。
# 只有本体关节时跟踪关节；有末端时跟踪末端，共存的关节用作构型引导。

# PLANNING/INFERENCE 的 stamp 为来源观测时间；TELEOP 可用发出时刻。
# frame_id 为末端参考坐标系，可使用虚拟 arm_base。
std_msgs/Header header

uint8 PLANNING=0
uint8 INFERENCE=1
uint8 TELEOP=2

# 命令来源，使用上述常量。
# PLANNING/INFERENCE 提供 time_from_start；TELEOP 为无时间单点目标。
uint8 source

# 任务类型预留，留空。
string task_type

# JointPoint 数组的关节名称顺序，具体名称见 README.md。
# 可追加夹爪名称；纯末端参考可空。
string[] joint_names
# CartesianPoint 和 wrenches 的末端名称顺序。
string[] frame_names

# 至少一个点；时间相对接收方约定原点递增，允许非均匀间隔，见 README.md。
robot_msgs/TrajectoryPoint[] points
