"""参考脚本共用的 ROS 会话与状态读取。

示例数据：Shadow 的 xCore 模型，右臂/B 组，角度 rad，位置 m。
右臂公开名称为下面 RIGHT_JOINT_NAMES；TCP 为 tcp_R，夹爪为 gripper_R。
其他机器人名称见 README.md 的名称表，按使用的机器人修改下面的示例常量。
本文件只依赖 robot_msgs 和 ROS 标准类型，不导入 WBC 模块。
"""

from contextlib import contextmanager
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from robot_msgs.srv import GetControlCfg, SwitchControlMode

RIGHT_JOINT_NAMES = [f'AR5-5_08R-W4C1C9-ZY2_joint_{index}' for index in range(1, 8)]
HEAD_JOINT_NAMES = ['Neck-joint', 'Head-joint']
TCP_NAME = 'tcp_R'
GRIPPER_NAME = 'gripper_R'


@contextmanager
def session(name):
    # executor 在线程中处理响应和反馈；示例主线程可等待 Future 或发送下一帧。
    # 保留 Python 的 KeyboardInterrupt，让脚本先取消/hold，再关闭 ROS。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = executor = client = thread = None
    try:
        node = Node(name)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        client = ExampleClient(node)
        thread = threading.Thread(target=executor.spin, name='example-feedback', daemon=True)
        thread.start()
        yield client
    finally:
        if executor is not None:
            stopped = executor.shutdown(timeout_sec=3.0)
            if thread is not None and thread.ident is not None:
                thread.join(3.0)
            if not stopped or (thread is not None and thread.is_alive()):
                raise TimeoutError('示例 ROS executor 尚未退出')
        if client is not None:
            client.close()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


class ExampleClient:
    def __init__(self, node):
        self.node = node
        self._handles, self._services = [], {}
        self._lock = threading.Lock()
        self._samples = {}
        for message_type, topic in (
            (JointState, '/joint_states'), (JointState, '/joint_command'),
            (JointState, '/joint_external_effort'),
            (PoseStamped, 'ee_states/' + TCP_NAME + '/pose'),
            (PoseStamped, 'ee_commands/' + TCP_NAME + '/pose'),
            (DiagnosticArray, 'control/diagnostics'),
        ):
            handle = node.create_subscription(
                message_type, topic, lambda message, topic=topic: self._record(topic, message), 10,
            )
            self._handles.append((node.destroy_subscription, handle))

    def ready(self, *, planning=True):
        # 服务可发现不代表节点 Active；不能用固定 sleep 代替生命周期检查。
        modules = ('control', 'planning') if planning else ('control',)
        for module in modules:
            self.until(lambda: self._is_active(module), '等待 ' + module + ' active', timeout_s=20.0)
        cfg = self.service(GetControlCfg, 'control/get_control_cfg')
        if not cfg.success or not set(RIGHT_JOINT_NAMES) <= set(cfg.joint_names):
            raise RuntimeError('示例名称布局与 Control 不匹配')
        self.until(lambda: self.positions(cfg.joint_names), '等待关节反馈')
        print('READY:', ', '.join(modules), flush=True)
        return cfg

    def _is_active(self, module):
        try:
            response = self.service(GetState, module + '/get_state', timeout_s=1.0)
        except TimeoutError:
            return False
        return response.current_state.id == State.PRIMARY_STATE_ACTIVE

    def mode(self, control_mode=SwitchControlMode.Request.TRAJECTORY, servoing_mode='position'):
        request = SwitchControlMode.Request(
            control_mode=control_mode, servoing_mode=servoing_mode)
        self.checked(SwitchControlMode, 'control/switch_control_mode', request)
        print('MODE:', control_mode, servoing_mode, flush=True)

    @staticmethod
    def wait(future, timeout_s=30.0):
        # 不在 ROS 回调中等待本回调组的 Future；此函数由示例主线程调用。
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(timeout_s):
            raise TimeoutError('ROS 响应超时')
        return future.result()

    def service(self, service_type, name, request=None, *, timeout_s=30.0):
        key = service_type, name
        if key not in self._services:
            handle = self.node.create_client(service_type, name)
            self._handles.append((self.node.destroy_client, handle))
            self._services[key] = handle
        handle = self._services[key]
        if not handle.wait_for_service(timeout_sec=min(5.0, timeout_s)):
            raise TimeoutError('服务尚未就绪: ' + name)
        # call_async 返回 Future；等待结果后仍要检查业务 success，见 checked。
        future = handle.call_async(service_type.Request() if request is None else request)
        try:
            return self.wait(future, timeout_s)
        except TimeoutError:
            future.cancel()
            raise

    def checked(self, service_type, name, request=None):
        result = self.service(service_type, name, request)
        if not result.success:
            raise RuntimeError(name + ': ' + getattr(result, 'message', '请求失败'))
        return result

    def transition(self, module, transition_id, expected):
        request = ChangeState.Request(transition=Transition(id=transition_id))
        self.checked(ChangeState, module + '/change_state', request)
        state = self.service(GetState, module + '/get_state').current_state.id
        if state != expected:
            raise RuntimeError(f'{module} 状态 {state}，预期 {expected}')

    def positions(self, names):
        message = self.joint_message('/joint_states', names)
        return None if message is None else [message.position[message.name.index(name)] for name in names]

    def joint_message(self, topic, names):
        with self._lock:
            messages = [message for (source, _), message in self._samples.items() if source == topic]
        return next((message for message in messages if set(names) <= set(message.name)), None)

    def sample(self, topic):
        with self._lock:
            return self._samples.get((topic, ()))

    def reached(self, names, target, *, tolerance=.002, timeout_s=10.0):
        def matches():
            actual = self.positions(names)
            if actual is not None and max(abs(a - b) for a, b in zip(actual, target)) < tolerance:
                return actual
        actual = self.until(matches, '等待实际反馈到达目标', timeout_s=timeout_s)
        print('OBSERVED:', dict(zip(names, actual)), flush=True)

    def until(self, predicate, description, *, timeout_s=5.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            diagnostics = self.sample('control/diagnostics')
            if diagnostics and any(s.level >= DiagnosticStatus.ERROR for s in diagnostics.status):
                raise RuntimeError('Control 错误: ' + str(diagnostics.status))
            value = predicate()
            if value:
                return value
            time.sleep(.01)
        raise TimeoutError(description)

    def hold(self):
        self.checked(Trigger, 'control/hold')

    def _record(self, topic, message):
        # 回调整帧替换；读者取得同一消息的 q/dq/effort/stamp，不拆成多次共享读取。
        names = tuple(message.name) if isinstance(message, JointState) else ()
        with self._lock:
            self._samples[topic, names] = message

    def keep_action_client(self, action):
        """在 executor 停止后释放 ActionClient。"""
        self._handles.append((type(action).destroy, action))

    def close(self):
        while self._handles:
            destroy, handle = self._handles.pop()
            destroy(handle)
