# 高频流式关节位置输入，用于 control/joint_command，需 JOINT_DIRECT 模式。
# 填写 name 和 position；velocity 可选，effort 留空。
# 跟随最新位置；停止发布后保持最后目标。

# 发出命令的时间。
std_msgs/Header header
# 关节名称；位置数组按此顺序填写，具体名称见 README.md。
string[] name
# 绝对目标，与 name 等长；rad/m，夹爪为 [0,1] 开度。
float64[] position
# 可选关节速度，rad/s 或 m/s。
float64[] velocity
# 关节力矩/力预留，留空。
float64[] effort
