"""One robot as the coordinator sees it: its interfaces, the last status we got, and our plan.

Design brief (EXAM_SPEC §4.2): the coordinator never waits for a robot. `navigate`, `load` and
`unload` are sent, and `on_done` is called later, when the robot answers. A failed robot never
answers, so `on_done` is never called for it (see Task 3).
"""
import math

from action_msgs.msg import GoalStatus
from fleet_interfaces.action import Navigate
from fleet_interfaces.msg import RobotStatus
from fleet_interfaces.srv import CargoOp
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient


def stamp_s(stamp):
    """builtin_interfaces/Time -> seconds (float)."""
    return stamp.sec + stamp.nanosec * 1e-9


class RobotHandle:
    def __init__(self, node, name):
        self.node = node
        self.name = name
        self.status = None       # last RobotStatus
        self.status_time = None  # its stamp, in seconds
        self.pose = None         # (x, y) from odom
        self.busy = False        # a navigate / load / unload of ours is in flight

        # Our plan for this robot. Callbacks update it; status is only used to rebuild it.
        # Add the fields you need.
        self.job = None          # the Job msg this robot is doing, or None
        self.loaded = False      # True once our load of self.job succeeded
        self.active_path = None  # the path of the navigate in flight
        self.failed = False      # we decided this robot has failed (Task 3)

        self._nav = ActionClient(node, Navigate, f'/{name}/navigate')
        self._cargo = {
            'load': node.create_client(CargoOp, f'/{name}/load'),
            'unload': node.create_client(CargoOp, f'/{name}/unload'),
        }
        node.create_subscription(RobotStatus, f'/{name}/status', self._on_status, 10)
        node.create_subscription(Odometry, f'/{name}/odom', self._on_odom, 10)

    def _on_status(self, msg):
        self.status = msg
        self.status_time = stamp_s(msg.header.stamp)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def status_age(self):
        """Seconds since the last status, or infinity if we never got one."""
        if self.status_time is None:
            return math.inf
        return self.node.now() - self.status_time

    def ready(self):
        """True if we may send this robot a request: its servers are up and its status is
        recent (we never command a robot we have not heard from lately)."""
        return (self.status_age() <= self.node.status_timeout
                and self._nav.server_is_ready()
                and all(c.service_is_ready() for c in self._cargo.values()))

    # navigate ------------------------------------------------------------------------------
    def navigate(self, path, on_done, on_progress=None):
        """Drive along `path` (path[0] must be the node the robot is on).
        on_done(success: bool, message: str, final_node: str) when the goal ends;
        on_progress(passed: int) while it drives: path[:passed] is behind the robot."""
        assert not self.busy, f'{self.name}: navigate while busy'
        self.busy = True
        self.node.get_logger().info(f'{self.name}: navigate {list(path)}')
        fb = (lambda m: on_progress(m.feedback.next_index + 1)) if on_progress else None
        fut = self._nav.send_goal_async(Navigate.Goal(path=list(path)), feedback_callback=fb)
        fut.add_done_callback(lambda f: self._on_goal_response(f, on_done))

    def _on_goal_response(self, fut, on_done):
        handle = fut.result()
        if not handle.accepted:
            on_done(False, 'goal rejected (see the fleet_sim log)', '')
            return
        handle.get_result_async().add_done_callback(lambda f: self._on_nav_result(f, on_done))

    def _on_nav_result(self, fut, on_done):
        self.busy = False
        wrapped = fut.result()
        r = wrapped.result
        ok = wrapped.status == GoalStatus.STATUS_SUCCEEDED and r.success
        on_done(ok, r.message, r.final_node)

    # load / unload -------------------------------------------------------------------------
    def cargo(self, op, job_id, on_done):
        """op is 'load' or 'unload'. on_done(success: bool, message: str) with the answer."""
        assert not self.busy, f'{self.name}: {op} while busy'
        self.busy = True
        self.node.get_logger().info(f'{self.name}: {op} {job_id}')
        res = self._cargo[op].call(CargoOp.Request(job_id=job_id))
        self.busy = False
        on_done(res.success, res.message)
