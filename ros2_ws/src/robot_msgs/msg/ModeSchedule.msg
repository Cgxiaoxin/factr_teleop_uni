# 离散模式调度预留，用于将接触等模式变化附在 Primitive 的几何路径上。
# 当前不执行非空调度；Primitive.mode_schedule 应保持空数组。

# 将 Primitive.paths 中的 points 顺序连接后的零基事件点索引。
uint32[] event_indices
# 各区间的离散模式；有 n 个事件时应有 n+1 个模式，具体模式值尚未定义。
uint32[] mode_sequence
