#!/usr/bin/env python3
"""PlanningAction：发送几何目标，接收进度，判断完成，按需取消。

运行：python3 action_planning_action.py --space joint
      python3 action_planning_action.py --space ee
      python3 action_planning_action.py --cancel-after 0.1
      python3 action_planning_action.py --positions J1 J2 J3 J4 J5 J6 J7
--positions 填调用方已确定的准备位，单位 rad。Action 成功后通过关节反馈确认准备位，再发送流式命令。
前提：Control/Planning 已 Active，运行配置允许控制右臂。示例名称见 _common.py。
示例数据：右臂；speed_scale=0.5；关节第 1 轴相对当前角度 +0.02/-0.02/0 rad；
末端相对当前 TCP 沿 x 偏移 1 mm，姿态不变，附当前关节构型引导。
目标不填写 time_from_start；规划起点采用当前反馈。
"""

import argparse
from copy import deepcopy
import math
import time

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from robot_msgs.action import PlanningAction
from robot_msgs.msg import GeometricPath, GeometricPoint, Primitive
from _common import RIGHT_JOINT_NAMES, TCP_NAME, session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--space', choices=('joint', 'ee'), default='joint')
    parser.add_argument('--cancel-after', type=float, help='接受 Goal 后多少秒请求取消')
    parser.add_argument('--positions', type=float, nargs=7, help='右臂准备位的七个绝对关节角，rad')
    args = parser.parse_args()
    if args.positions is not None and (args.space != 'joint' or not all(map(math.isfinite, args.positions))):
        parser.error('--positions 需要 joint，七个关节角必须有限')
    if args.cancel_after is not None and (not math.isfinite(args.cancel_after) or args.cancel_after < 0):
        parser.error('--cancel-after 必须为有限非负秒数')
    with session('planning_example') as client:
        client.ready()
        client.mode()
        primitive = make_primitive(client, args.space, args.positions)
        action = ActionClient(client.node, PlanningAction, 'planning/planning_action')
        client.keep_action_client(action)
        handle = result_future = None

        def feedback(message):
            # 进度由服务端主动推送，不需要另设“查询进度”service。
            # phase 可能跳过中间状态；不能用 executing 判断任务已经完成。
            print('FEEDBACK:', message.feedback.phase, flush=True)

        try:
            if not action.wait_for_server(timeout_sec=5.0):
                raise TimeoutError('PlanningAction server 不可用')
            # 1. send_goal_async 返回接受/拒绝结果；执行终态由 get_result_async 获取。
            goal = PlanningAction.Goal(primitive=primitive)
            handle = client.wait(action.send_goal_async(goal, feedback_callback=feedback))
            if not handle.accepted:
                raise RuntimeError('规划 Goal 被拒绝；检查节点状态、输入和在途 Goal')
            # 2. 用同一 GoalHandle 获取终态 Future；executor 在后台继续收反馈。
            result_future = handle.get_result_async()
            started, cancel_sent = time.monotonic(), False
            while not result_future.done():
                # done() 可非阻塞检查。主线程也可在这里处理应用自己的工作。
                elapsed = time.monotonic() - started
                if elapsed > 30.0:
                    raise TimeoutError('示例等待规划/执行终态超时')
                if args.cancel_after is not None and elapsed >= args.cancel_after and not cancel_sent:
                    reply = client.wait(handle.cancel_goal_async())
                    print('CANCEL ACCEPTED' if reply.goals_canceling else 'CANCEL NOT ACCEPTED', flush=True)
                    # 取消被接受只表示进入 CANCELING，仍继续等 result_future。
                    cancel_sent = True
                time.sleep(.01)
            # 3. done 只表示有结果；同时检查 ROS GoalStatus 和业务 state。
            wrapped = result_future.result()
            result = wrapped.result
            if wrapped.status == GoalStatus.STATUS_SUCCEEDED and result.state == 'succeeded':
                check_actual(client, primitive, args.space)
            elif wrapped.status == GoalStatus.STATUS_CANCELED and result.state == 'cancelled':
                print('Planning 委托已取消，可以提交下一 Goal', flush=True)
            else:
                raise RuntimeError(f'规划失败: {result.failure_kind}: {result.message}')
            print('RESULT:', result.state, flush=True)
            print('PASS planning', args.space, flush=True)
        finally:
            # 异常/Ctrl+C 时也先取消并收取终态；不能销毁仍在使用的 ActionClient。
            if handle is not None and handle.accepted and result_future is not None and not result_future.done():
                client.wait(handle.cancel_goal_async())
                client.wait(result_future)


def make_primitive(client, space, positions=None):
    start = client.positions(RIGHT_JOINT_NAMES)
    primitive = Primitive(task_type='joint_path', speed_scale=.5, joint_names=RIGHT_JOINT_NAMES)
    points = []
    if positions is not None:
        points = [GeometricPoint(joint_positions=positions)]
    elif space == 'joint':
        for offset in (.02, -.02, 0.0):
            target = start.copy()
            target[0] += offset
            points.append(GeometricPoint(joint_positions=target))
    else:
        actual = client.until(lambda: client.sample('ee_states/' + TCP_NAME + '/pose'), '等待 TCP 反馈')
        primitive.task_type = 'cartesian_path'
        primitive.frame_id, primitive.frame_names = actual.header.frame_id, [TCP_NAME]
        pose = deepcopy(actual.pose)
        pose.position.x += .001
        points = [GeometricPoint(poses=[pose], joint_positions=start.copy())]
    primitive.paths = [GeometricPath(points=points)]
    return primitive


def check_actual(client, primitive, space):
    # Action 成功采用服务端的完成条件；应用如需到位判断，另看实际观测。
    final = primitive.paths[-1].points[-1]
    if space == 'joint':
        client.reached(RIGHT_JOINT_NAMES, final.joint_positions)
    else:
        target = final.poses[-1].position
        def at_target():
            measured = client.sample('ee_states/' + TCP_NAME + '/pose').pose.position
            return math.dist((measured.x, measured.y, measured.z), (target.x, target.y, target.z)) < .0002
        client.until(at_target, '等待实际 TCP 到达目标')
        print('OBSERVED TCP: within 0.2 mm of target', flush=True)


if __name__ == '__main__':
    main()
