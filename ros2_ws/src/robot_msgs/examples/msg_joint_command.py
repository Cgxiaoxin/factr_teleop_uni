#!/usr/bin/env python3
"""关节遥操：发布位置，停止更新后检查最后输入继续保持。

运行：python3 msg_joint_command.py
示例数据：250 Hz，共 501 帧；右臂位置取自当前反馈，只改右臂第 1 轴；
位置为 0.03 rad、0.5 Hz 正弦加 0→0.015 rad 斜坡。velocity/effort 留空。
前提为 Control Active；先切 JOINT_DIRECT，结束后 hold 并恢复 TRAJECTORY。
停止发布后继续平滑到最后目标。
"""

import math
import time

from robot_msgs.msg import JointCommand
from robot_msgs.srv import SwitchControlMode
from rclpy.qos import QoSProfile, ReliabilityPolicy
from _common import RIGHT_JOINT_NAMES, session


def main():
    with session('teleop_example') as client:
        client.ready(planning=False)
        client.mode(SwitchControlMode.Request.JOINT_DIRECT)
        names = list(RIGHT_JOINT_NAMES)
        start = client.positions(names)
        joint = names.index(RIGHT_JOINT_NAMES[0])
        # 高频位置输入只需最新帧，BEST_EFFORT/depth=1 与订阅端一致。
        publisher = client.node.create_publisher(
            JointCommand, 'control/joint_command',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        client.until(lambda: publisher.get_subscription_count() > 0, '等待关节流订阅者')
        try:
            begin = time.monotonic()
            for index in range(501):
                target = start.copy()
                target[joint] += .03 * math.sin(2 * math.pi * .5 * index / 250) + .015 * index / 500
                message = JointCommand(name=names, position=target)
                message.header.stamp = client.node.get_clock().now().to_msg()
                publisher.publish(message)
                time.sleep(max(0.0, begin + (index + 1) / 250 - time.monotonic()))
            # 不发布零速度或停车命令；最后输入的位置自然保留。
            client.reached(names, target)
            time.sleep(.25)
            client.reached(names, target)
            print('PASS teleop: input stopped, last target retained', flush=True)
        finally:
            try:
                client.hold()
                client.mode(SwitchControlMode.Request.TRAJECTORY)
            finally:
                client.node.destroy_publisher(publisher)


if __name__ == '__main__':
    main()
