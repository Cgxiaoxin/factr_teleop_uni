#!/usr/bin/env python3
"""MoveJointGroups：设置头部关节位置，并读取反馈。

运行：python3 srv_move_joint_groups.py
示例数据：完整头部组 Neck-joint/Head-joint，第一轴相对当前值 +0.01 rad 后恢复；
速度与到位区使用机器人配置；wait=[True] 等待完成。
先停用 Planning，再停用 Control；准备服务在 Inactive 执行。
结束时先激活 Control，再激活 Planning；步骤失败也尝试按依赖顺序恢复。
"""

from lifecycle_msgs.msg import State, Transition
from robot_msgs.srv import MoveJointGroups
from std_srvs.srv import Trigger
from _common import HEAD_JOINT_NAMES, session


def main():
    with session('preparation_example') as client:
        client.ready()
        # 先关闭上游委托准入，再让 Control 进入允许辅助轴操作的准备阶段。
        client.transition('planning', Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE)
        try:
            client.transition('control', Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE)
            try:
                client.checked(Trigger, 'control/refresh_state')
                names = HEAD_JOINT_NAMES
                start = client.until(lambda: client.positions(names), '等待头部关节反馈')
                for offset in (.01, 0.0):
                    target = start.copy()
                    target[0] += offset
                    client.checked(MoveJointGroups, 'control/move_joint_groups', MoveJointGroups.Request(
                        joint_names=names, positions=target, wait=[True]))
                    # 服务响应不代替实际状态；刷新后按真实关节值检查目标。
                    client.checked(Trigger, 'control/refresh_state')
                    client.reached(names, target)
            finally:
                client.transition('control', Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)
        finally:
            client.transition('planning', Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)
        client.ready()
        print('PASS preparation: refreshed, moved, restored active', flush=True)


if __name__ == '__main__':
    main()
