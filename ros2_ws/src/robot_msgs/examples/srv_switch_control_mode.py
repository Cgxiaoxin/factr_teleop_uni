#!/usr/bin/env python3
"""模式 service：构造请求、等待结果，再查询设备状态确认。

运行：python3 srv_switch_control_mode.py --rt-group AB
仅切换左臂设备模式：python3 srv_switch_control_mode.py --arm L
省略 --arm 时切换双臂；单臂切换保持另一臂原模式。
示例数据：control_mode=TRAJECTORY；设备模式依次为
position → impedance → drag → idle → position。
前提：Control Active、无在途有限 Action。处于 drag/idle 的臂不接受目标，观测继续更新。
"""

import argparse

from robot_msgs.srv import GetControlCfg, SwitchControlMode
from _common import session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", choices=("L", "R"), default="")
    parser.add_argument("--rt-group", choices=("A", "B", "AB"), default="")
    args = parser.parse_args()
    if args.arm and args.rt_group:
        parser.error("选择 --rt-group 时不要同时指定 --arm")
    with session('mode_example') as client:
        cfg = client.ready(planning=False)
        names = list(cfg.joint_names)
        switch = client.node.create_client(SwitchControlMode, 'control/switch_control_mode')
        query = client.node.create_client(GetControlCfg, 'control/get_control_cfg')
        try:
            for handle in (switch, query):
                if not handle.wait_for_service(timeout_sec=5.0):
                    raise TimeoutError('模式服务不可用: ' + handle.srv_name)
            for mode in ('position', 'impedance', 'drag', 'idle', 'position'):
                request = SwitchControlMode.Request(
                    control_mode=SwitchControlMode.Request.TRAJECTORY,
                    servoing_mode=mode, arm=args.arm, rt_group=args.rt_group)
                # Future 完成与业务成功是两件事，必须检查 success。
                reply = client.wait(switch.call_async(request))
                if not reply.success:
                    raise RuntimeError('模式切换失败: ' + reply.message)
                current = client.wait(query.call_async(GetControlCfg.Request()))
                modes = dict(zip(current.arm_names, current.arm_servoing_modes))
                if args.arm:
                    expected = {args.arm: mode}
                else:
                    active = {arm for letter, arm in (("A", "L"), ("B", "R"))
                              if letter in current.rt_group}
                    expected = {arm: mode if arm in active or mode == 'idle' else 'position'
                                for arm in modes}
                if (not current.success or any(modes.get(arm) != value for arm, value in expected.items())
                        or (args.rt_group and current.rt_group != args.rt_group)):
                    raise RuntimeError('设备模式查询与切换请求不一致')
                stamp = client.joint_message('/joint_states', names).header.stamp
                client.until(lambda: client.joint_message('/joint_states', names).header.stamp != stamp,
                             '等待 ' + mode + ' 下的新观测')
                print('CONFIRMED:', mode, 'fresh observation', flush=True)
            print('PASS modes: position restored', flush=True)
        finally:
            client.node.destroy_client(query)
            client.node.destroy_client(switch)


if __name__ == '__main__':
    main()
