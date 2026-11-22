"""ROS 2 client for the Unitree R1 locomotion ("sport") RPC service.

Speaks the same request/response protocol as unitree_sdk2py's LocoClient, but
over rclpy + unitree_api messages, so it uses the workspace's ROS 2 DDS setup
instead of the Python cyclonedds bindings.

Two ways to call:
  * send() / the *Async wrappers: non-blocking, safe from any callback. The
    result (code, data, round-trip seconds) is passed to an optional callback
    when the response arrives, or with RPC_ERR_CLIENT_API_TIMEOUT if none does.
  * call() / the plain wrappers: block until the response. Only use these
    from outside the executor's callbacks (e.g. a script with a background
    spin thread) or under a MultiThreadedExecutor -- from a callback on a
    single-threaded executor they wait out the full timeout, because the
    response callback can't run until the blocked callback returns.
"""
import json
import threading
import time

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from unitree_api.msg import Request, Response

# API ids (unitree_sdk2py/r1/loco/r1_loco_api.py)
API_GET_FSM_ID = 7001
API_SET_FSM_ID = 7101
API_SET_VELOCITY = 7105
API_SET_ARM_TASK = 7106

# Client-side error codes (unitree_sdk2py/rpc/internal.py)
RPC_ERR_CLIENT_SEND = 3102
RPC_ERR_CLIENT_API_TIMEOUT = 3104

_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class _Pending:
    __slots__ = ('sent_at', 'api_id', 'callback')

    def __init__(self, sent_at, api_id, callback):
        self.sent_at = sent_at
        self.api_id = api_id
        self.callback = callback


class LocoClient:
    """Call R1 loco APIs from an existing node."""

    def __init__(self, node: Node, service: str = 'sport', timeout: float = 10.0,
                 settle: float = 0.5):
        self._node = node
        self.timeout = timeout
        self.settle = settle
        self._pub = node.create_publisher(Request, f'/api/{service}/request', _QOS)
        # Own callback group, so under a MultiThreadedExecutor responses can be
        # handled while another callback is blocked in call()
        self._sub = node.create_subscription(
            Response, f'/api/{service}/response', self._on_response, _QOS,
            callback_group=MutuallyExclusiveCallbackGroup())
        self._pending = {}  # request id -> _Pending
        self._lock = threading.Lock()
        self._first_shake_hand_stage = False
        self._ready = False
        self._connected_since = None

    # ---- connection ------------------------------------------------------

    def service_connected(self) -> bool:
        """Non-blocking: True once the robot's service has been matched on both
        topics for `settle` seconds.

        Requests are volatile, so a request sent before the robot has matched
        our request writer -- or a response sent before its response writer
        has matched our reader -- is silently lost. Graph discovery can run
        slightly ahead of endpoint matching on the robot's side, hence the
        settle time (the SDK's ClientStub sleeps for the same reason).
        """
        if self._ready:
            return True
        if (self._pub.get_subscription_count() > 0
                and self._node.count_publishers(self._sub.topic_name) > 0):
            now = time.monotonic()
            if self._connected_since is None:
                self._connected_since = now
            self._ready = now - self._connected_since >= self.settle
        else:
            self._connected_since = None
        return self._ready

    def wait_for_service(self, timeout: float = None) -> bool:
        """Block until service_connected(), or the timeout expires."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while not self.service_connected():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        return True

    # ---- transport -------------------------------------------------------

    def send(self, api_id: int, parameter: dict = None, callback=None):
        """Publish a request without waiting. Returns the request id, or None
        if the service isn't connected yet (nothing is sent).

        callback(code, data, rtt_seconds) runs on the executor thread when the
        response arrives, or with code RPC_ERR_CLIENT_API_TIMEOUT (data None)
        once the request is older than `timeout` -- checked on later sends.
        """
        if not self.service_connected():
            return None
        req = self._make_request(api_id, parameter)
        req_id = req.header.identity.id
        expired = []
        with self._lock:
            now = time.monotonic()
            for rid, p in list(self._pending.items()):
                if now - p.sent_at > self.timeout:
                    expired.append(self._pending.pop(rid))
            self._pending[req_id] = _Pending(now, api_id, callback)
        for p in expired:
            if p.callback is not None:
                p.callback(RPC_ERR_CLIENT_API_TIMEOUT, None, now - p.sent_at)
        self._pub.publish(req)
        return req_id

    def call(self, api_id: int, parameter: dict = None):
        """Send a request and block for the response. Returns (code, data_str);
        data_str is None on error. See the module docstring for where this is
        safe to use."""
        if not self.wait_for_service():
            self._node.get_logger().error(f'no subscriber on {self._pub.topic_name}')
            return RPC_ERR_CLIENT_SEND, None

        done = threading.Event()
        result = [RPC_ERR_CLIENT_API_TIMEOUT, None]

        def on_done(code, data, _rtt):
            result[0], result[1] = code, data
            done.set()

        req_id = self.send(api_id, parameter, on_done)
        if not done.wait(self.timeout):
            with self._lock:
                self._pending.pop(req_id, None)
            return RPC_ERR_CLIENT_API_TIMEOUT, None
        return result[0], result[1]

    def _make_request(self, api_id, parameter):
        req = Request()
        req.header.identity.id = time.monotonic_ns()
        req.header.identity.api_id = api_id
        req.header.lease.id = 0
        req.header.policy.priority = 0
        req.header.policy.noreply = False
        req.parameter = json.dumps(parameter or {})
        return req

    def _on_response(self, msg: Response):
        with self._lock:
            p = self._pending.pop(msg.header.identity.id, None)
        if p is None:
            return  # someone else's request, or one we already timed out
        code = msg.header.status.code
        if p.callback is not None:
            p.callback(code, msg.data if code == 0 else None, time.monotonic() - p.sent_at)

    # ---- API wrappers (mirror unitree_sdk2py.r1.loco.LocoClient) ----------

    def GetFsmId(self):
        code, data = self.call(API_GET_FSM_ID)
        if code != 0 or not data:
            return code, None
        return code, json.loads(data).get('data')

    def SetFsmId(self, fsm_id: int) -> int:
        return self.call(API_SET_FSM_ID, {'data': fsm_id})[0]

    def SetVelocity(self, vx: float, vy: float, omega: float, duration: float = 1.0) -> int:
        return self.call(API_SET_VELOCITY,
                         {'velocity': [vx, vy, omega], 'duration': duration})[0]

    def SetTaskId(self, task_id: int) -> int:
        return self.call(API_SET_ARM_TASK, {'data': task_id})[0]

    def Damp(self):
        return self.SetFsmId(1)

    def Stance(self):
        return self.SetFsmId(4)

    def Start(self):
        return self.SetFsmId(811)

    def Lie2StandUp(self):
        return self.SetFsmId(701)

    def StandUp2Lie(self):
        return self.SetFsmId(702)

    def ZeroTorque(self):
        return self.SetFsmId(0)

    def StopMove(self):
        return self.SetVelocity(0.0, 0.0, 0.0)

    def Move(self, vx: float, vy: float, vyaw: float, continuous_move: bool = False):
        return self.SetVelocity(vx, vy, vyaw, 864000.0 if continuous_move else 1.0)

    def WaveHand(self, turn_flag: bool = False):
        return self.SetTaskId(1 if turn_flag else 0)

    def ShakeHand(self, stage: int = -1):
        if stage == 0:
            self._first_shake_hand_stage = False
            return self.SetTaskId(2)
        if stage == 1:
            self._first_shake_hand_stage = True
            return self.SetTaskId(3)
        self._first_shake_hand_stage = not self._first_shake_hand_stage
        return self.SetTaskId(3 if self._first_shake_hand_stage else 2)

    # ---- non-blocking wrappers (for use inside callbacks) ------------------

    def MoveAsync(self, vx: float, vy: float, vyaw: float, duration: float = 1.0,
                  callback=None):
        """Velocity command that doesn't wait. The robot keeps the velocity for
        `duration` seconds, so resend faster than that to keep moving."""
        return self.send(API_SET_VELOCITY,
                         {'velocity': [vx, vy, vyaw], 'duration': duration}, callback)

    def StopMoveAsync(self, callback=None):
        return self.MoveAsync(0.0, 0.0, 0.0, callback=callback)
