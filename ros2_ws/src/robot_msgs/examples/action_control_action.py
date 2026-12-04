#!/usr/bin/env python3
"""ControlAction：执行已有轨迹，接收参考进度，判断终态和取消结果。

运行：python3 action_control_action.py
      python3 action_control_action.py --cancel-after 0.2
前提：Control 已 Active；脚本先切为 TRAJECTORY + position。
成功表示末点的控制段已交付。确认实际位置时读取关节状态。
示例数据：右臂关节位置取自反馈，只改变右臂第 1 轴；
第 1 点 time_from_start=1 s、偏移 +0.03 rad；第 2 点为 2 s、偏移 0 rad。
速度/加速度不提供，保持空数组。
"""

import argparse
from copy import deepcopy
import math
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from rclpy.action import ActionClient
from robot_msgs.action import ControlAction
from robot_msgs.msg import JointPoint, Trajectory, TrajectoryPoint
from _common import RIGHT_JOINT_NAMES, session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cancel-after', type=float, help='接受 Goal 后多少秒请求取消')
    args = parser.parse_args()
    if args.cancel_after is not None and (not math.isfinite(args.cancel_after) or args.cancel_after < 0):
        parser.error('--cancel-after 必须为有限非负秒数')
    with session('control_action_example') as client:
        client.ready(planning=False)
        client.mode()
        action = ActionClient(client.node, ControlAction, 'control/control_action')
        client.keep_action_client(action)
        handle = result_future = None
        reported_at = 0.0

        def feedback(message):
            nonlocal reported_at
            # reference_index/time 用于显示参考进度；完成与实际到位分别读取 Result 和状态。
            if time.monotonic() - reported_at >= .5:
                value = message.feedback
                seconds = value.reference_time.sec + value.reference_time.nanosec * 1e-9
                print('FEEDBACK:', value.reference_index, f'{seconds:.3f} s', flush=True)
                reported_at = time.monotonic()

        try:
            if not action.wait_for_server(timeout_sec=5.0):
                raise TimeoutError('ControlAction server 不可用')
            trajectory = make_trajectory(client, list(RIGHT_JOINT_NAMES))
            # 1. 发 Goal 并注册反馈；接受后才能获取该 Goal 的结果或请求取消。
            goal = ControlAction.Goal(trajectory=trajectory)
            handle = client.wait(action.send_goal_async(goal, feedback_callback=feedback))
            if not handle.accepted:
                raise RuntimeError('执行 Goal 被拒绝；先取消当前 Goal 或修正输入')
            result_future = handle.get_result_async()
            started, cancel_sent = time.monotonic(), False
            # 2. done() 是非阻塞查询。后台 executor 继续接收进度和结果。
            while not result_future.done():
                elapsed = time.monotonic() - started
                if elapsed > 30.0:
                    raise TimeoutError('示例等待执行终态超时')
                if args.cancel_after is not None and elapsed >= args.cancel_after and not cancel_sent:
                    reply = client.wait(handle.cancel_goal_async())
                    print('CANCEL ACCEPTED' if reply.goals_canceling else 'CANCEL NOT ACCEPTED', flush=True)
                    # 有取消回执仍须等待终态，不能立即发新 Goal 抢占。
                    cancel_sent = True
                time.sleep(.01)
            # 3. Future 已完成可能是成功、取消或失败，必须检查状态而非只看 done。
            wrapped = result_future.result()
            result = wrapped.result
            if wrapped.status == GoalStatus.STATUS_SUCCEEDED and result.state == 'succeeded':
                client.reached(trajectory.joint_names, trajectory.points[-1].joint_point.positions)
            elif wrapped.status == GoalStatus.STATUS_CANCELED and result.state == 'cancelled':
                print('执行委托已取消，可以切模式或提交下一 Goal', flush=True)
            else:
                raise RuntimeError(f'执行失败: {result.failure_kind}: {result.message}')
            print('RESULT:', result.state, flush=True)
            print('PASS control_action', flush=True)
        finally:
            if handle is not None and handle.accepted and result_future is not None and not result_future.done():
                client.wait(handle.cancel_goal_async())
                client.wait(result_future)


def make_trajectory(client, names):
    observation = client.joint_message('/joint_states', names)
    start = [observation.position[observation.name.index(name)] for name in names]
    index = names.index(RIGHT_JOINT_NAMES[0])
    points = []
    for seconds, offset in ((1, .03), (2, 0.0)):
        target = start.copy()
        target[index] += offset
        points.append(TrajectoryPoint(time_from_start=[Duration(sec=seconds)],
                                      joint_point=JointPoint(positions=target)))
    return Trajectory(header=deepcopy(observation.header), joint_names=names, source=Trajectory.PLANNING, points=points)


if __name__ == '__main__':
    main()
