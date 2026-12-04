#!/usr/bin/env python3
"""Trajectory：推理 chunk 或末端遥操流，以实际反馈判断最终目标。

运行：python3 msg_trajectory.py [--space joint|ee] [--time-origin stamp|receipt]
      python3 msg_trajectory.py --source teleop --space ee
      python3 msg_trajectory.py --source teleop --space ee --reference-frame arm_base --pose X Y Z QX QY QZ QW
arm_base 的 pose 填调用方已知的右臂基座下初始 TCP 位姿；robot_base 默认从反馈取初始位姿。
推理默认 10 Hz，每次三点；遥操末端 50 Hz，每次一个无时间点。
示例数据：source=INFERENCE；每 100 ms 发布三点窗口，首个窗口点时间为 100/200/300 ms；
关节为右臂第 1 轴相对当前值的 0.03 rad、0.5 Hz 正弦；TCP 为沿所选坐标系 x 的 1 mm 正弦。
运行约 2 s 后给固定末值：关节 +0.015 rad 或 TCP x+0.5 mm。
使用默认 stamp 接入配置。stamp 继承生成目标所用观测；
本例始终基于初始观测，点时间为 elapsed+100/200/300 ms。
"""

import argparse
from copy import deepcopy
import math
import time

from builtin_interfaces.msg import Duration
from robot_msgs.msg import CartesianPoint, JointPoint, Trajectory, TrajectoryPoint
from rclpy.qos import QoSProfile, ReliabilityPolicy
from _common import RIGHT_JOINT_NAMES, TCP_NAME, session


def main():
    args = parse_args()
    with session('rolling_reference_example') as client:
        client.ready(planning=False)
        client.mode()
        names = list(RIGHT_JOINT_NAMES)
        observation = client.joint_message('/joint_states', names)
        start = [observation.position[observation.name.index(name)] for name in names]
        frame = TCP_NAME
        topic = 'ee_states/' + frame + '/pose'
        pose = client.until(lambda: client.sample(topic), '等待 TCP 反馈') if args.space == 'ee' else None
        pose = deepcopy(pose)
        if pose is not None:
            if args.reference_frame == 'arm_base':
                pose.header.frame_id = 'arm_base'
            if args.pose is not None:
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = args.pose[:3]
                q = pose.pose.orientation
                q.x, q.y, q.z, q.w = args.pose[3:]
        stamp = observation.header.stamp if pose is None else pose.header.stamp
        # depth=1 保留待发送的最新参考。
        publisher = client.node.create_publisher(
            Trajectory, 'control/trajectory', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        client.until(lambda: publisher.get_subscription_count() > 0, '等待轨迹订阅者')
        try:
            publish_stream(client, publisher, args, names, start, pose, stamp)
            if pose is None:
                final_target = start.copy()
                final_target[names.index(RIGHT_JOINT_NAMES[0])] += .015
                client.reached(names, final_target)
            else:
                def at_target():
                    actual = client.sample(topic).pose.position
                    target = pose.pose.position
                    return math.dist((actual.x, actual.y, actual.z),
                                     (target.x + .0005, target.y, target.z)) < .0001
                if args.reference_frame == 'arm_base':
                    # 反馈在整机基座下；应用需用自己的坐标变换判断到位。
                    print('SENT arm_base reference; last target remains active', flush=True)
                else:
                    client.until(at_target, '等待实际 TCP 到达末值', timeout_s=10.0)
            if args.reference_frame == 'robot_base':
                print('PASS rolling_reference', args.space, flush=True)
        finally:
            try:
                if args.reference_frame == 'robot_base':
                    client.hold()
            finally:
                client.node.destroy_publisher(publisher)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--space', choices=('joint', 'ee'), default='joint')
    parser.add_argument('--source', choices=('inference', 'teleop'), default='inference')
    parser.add_argument('--time-origin', choices=('stamp', 'receipt'), default='stamp')
    parser.add_argument('--reference-frame', choices=('robot_base', 'arm_base'), default='robot_base')
    parser.add_argument('--pose', type=float, nargs=7, metavar=('X', 'Y', 'Z', 'QX', 'QY', 'QZ', 'QW'))
    args = parser.parse_args()
    if args.source == 'teleop' and args.space != 'ee':
        parser.error('关节遥操使用 msg_joint_command.py')
    if args.reference_frame == 'arm_base' and (args.space != 'ee' or args.pose is None):
        parser.error('arm_base 需要 --space ee 和基座下的 --pose')
    if args.pose is not None and (args.space != 'ee' or not all(map(math.isfinite, args.pose))):
        parser.error('--pose 仅供末端使用，七个值必须有限')
    if args.pose is not None and sum(value*value for value in args.pose[3:]) == 0:
        parser.error('--pose 四元数不能全零')
    return args


def publish_stream(client, publisher, args, names, start, pose, stamp):
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    begin = time.monotonic()
    rate = 50 if args.source == 'teleop' else 10
    for index in range(2 * rate):
        now = client.node.get_clock().now()
        elapsed = (now.nanoseconds - stamp_ns) * 1e-9
        publisher.publish(reference(
            names, start, pose, elapsed,
            stamp=now.to_msg() if args.source == 'teleop' else stamp,
            source=args.source, time_origin=args.time_origin))
        time.sleep(max(0.0, begin + (index + 1) / rate - time.monotonic()))
    now = client.node.get_clock().now()
    elapsed = (now.nanoseconds - stamp_ns) * 1e-9
    publisher.publish(reference(
        names, start, pose, elapsed,
        stamp=now.to_msg() if args.source == 'teleop' else stamp, final=True,
        source=args.source, time_origin=args.time_origin))


def reference(names, start, pose, elapsed, *, stamp, final=False, source='inference', time_origin='stamp'):
    message = Trajectory(source=Trajectory.TELEOP if source == 'teleop' else Trajectory.INFERENCE)
    message.header.stamp = deepcopy(stamp)
    if pose is None:
        message.joint_names = names
    else:
        message.header.frame_id = pose.header.frame_id
        message.frame_names = [TCP_NAME]
    for delay_ms in ((0,) if source == 'teleop' else (100, 200, 300)):
        amount = .5 if final else math.sin(2 * math.pi * .5 * (elapsed + delay_ms / 1000))
        point = TrajectoryPoint()
        if source == 'inference':
            relative_time = delay_ms / 1000 + (elapsed if time_origin == 'stamp' else 0)
            total_ns = round(relative_time * 1e9)
            point.time_from_start = [Duration(sec=total_ns // 1_000_000_000, nanosec=total_ns % 1_000_000_000)]
        if pose is None:
            target = start.copy()
            target[names.index(RIGHT_JOINT_NAMES[0])] += .03 * amount
            point.joint_point = JointPoint(positions=target)
        else:
            target = deepcopy(pose.pose)
            target.position.x += .001 * amount
            point.cartesian_point = CartesianPoint(poses=[target])
        message.points.append(point)
    return message


if __name__ == '__main__':
    main()
