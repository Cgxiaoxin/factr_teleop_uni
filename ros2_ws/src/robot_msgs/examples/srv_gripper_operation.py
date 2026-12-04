#!/usr/bin/env python3
"""夹爪开闭：调用专用的开关服务（使用标准 SetBool 类型），并读取实际开度。

示例夹爪名：gripper_R。
请求 data=True 闭合，False 张开；响应 success/message 表示执行结果。
实际开度从 /joint_states 读取，0 闭合、1 张开。
"""

from std_srvs.srv import SetBool
from _common import GRIPPER_NAME, session


def main():
    with session('gripper_example') as client:
        client.ready(planning=False)
        service = client.node.create_client(SetBool, 'control/grippers/' + GRIPPER_NAME + '/set_closed')
        try:
            if not service.wait_for_service(timeout_sec=5.0):
                raise TimeoutError('夹爪服务不可用: ' + service.srv_name)
            for closed in (True, False):
                # call_async 返回 Future；executor 继续处理响应和状态订阅。
                response = client.wait(service.call_async(SetBool.Request(data=closed)))
                if not response.success:
                    raise RuntimeError('夹爪开合失败: ' + response.message)
                client.reached([GRIPPER_NAME], [0.0 if closed else 1.0])
            print('PASS gripper_operation: closed -> open', flush=True)
        finally:
            client.node.destroy_client(service)


if __name__ == '__main__':
    main()
