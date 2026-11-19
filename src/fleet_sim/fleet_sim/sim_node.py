"""fleet_sim: runs the World and exposes it over ROS 2.

One process, two nodes:
  /fleet_sim  - drives /clock, robots (navigate, load, unload, status, odom, TF), /map_graph,
                /fleet/events and RViz markers
  /job_board  - /jobs and /jobs/done; created when the scenario says the board comes up

The world steps on a wall-clock timer (sim_rate_hz * real_time_factor steps per second).
Action and service callbacks run on other executor threads and wait for the world to finish
the request, so a slow load blocks only the caller, never the simulation.
"""
import math
import signal
import threading

import rclpy
from builtin_interfaces.msg import Time
from fleet_interfaces.action import Navigate
from fleet_interfaces.msg import FleetEvent, Job, MapEdge, MapGraph, MapNode, RobotStatus
from fleet_interfaces.srv import CargoOp
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from fleet_sim import markers
from fleet_sim.scenario import load_scenario
from fleet_sim.world import FAULT, World

WAIT_POLL_S = 0.02      # wall seconds between checks while a callback waits on the world
FEEDBACK_PERIOD_S = 0.2  # sim seconds; at most one feedback per poll, so ~0.2 s up to RTF 10


def latched(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_time(t: float) -> Time:
    # Round once to whole nanoseconds: rounding only the fraction turns t = 1.99999999997
    # into 1.0 s, a jump back in time.
    sec, nanosec = divmod(round(t * 1e9), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


class Pending:
    """A request handed to the world, waiting for its completion event."""

    def __init__(self):
        self.done = threading.Event()
        self.result = None


class JobBoard(Node):
    def __init__(self):
        super().__init__('job_board')
        self.jobs_pub = self.create_publisher(Job, '/jobs', latched(100))
        self.done_pub = self.create_publisher(String, '/jobs/done', latched(100))

    def publish_job(self, job):
        msg = Job(id=job.id, pickup=job.pickup, dropoff=job.dropoff,
                  priority=Job.PRIORITY_URGENT if job.priority == 'urgent'
                  else Job.PRIORITY_NORMAL,
                  deadline=to_time(job.deadline_s))
        self.jobs_pub.publish(msg)

    def publish_done(self, job_id):
        self.done_pub.publish(String(data=job_id))


class SimNode(Node):
    def __init__(self):
        super().__init__('fleet_sim')
        scenario_path = self.declare_parameter('scenario', '').value
        self.sim_rate = self.declare_parameter('sim_rate_hz', 50.0).value
        rtf = self.declare_parameter('real_time_factor', 1.0).value
        self.status_every = self._ticks(self.declare_parameter('status_rate_hz', 5.0).value)
        self.odom_every = self._ticks(self.declare_parameter('odom_rate_hz', 20.0).value)
        self.marker_every = self._ticks(self.declare_parameter('marker_rate_hz', 10.0).value)
        self.publish_events = self.declare_parameter('publish_events', True).value

        self.scenario = load_scenario(scenario_path)
        self.world = World(self.scenario)
        self.lock = threading.Lock()
        self.stopping = False
        self.tick = 0
        self.dt = 1.0 / self.sim_rate
        self.job_board = None
        self.executor_ref = None
        self.nav_pending: dict[str, Pending] = {}
        self.cargo_pending: dict[str, Pending] = {}

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.map_pub = self.create_publisher(MapGraph, '/map_graph', latched(1))
        self.events_pub = self.create_publisher(FleetEvent, '/fleet/events', 100)
        self.map_markers_pub = self.create_publisher(markers.MarkerArray, '/fleet/map_markers',
                                                     latched(1))
        self.robot_markers_pub = self.create_publisher(markers.MarkerArray,
                                                       '/fleet/robot_markers', 1)
        self.tf = TransformBroadcaster(self)

        calls = ReentrantCallbackGroup()
        # Robot interfaces live for the whole run: destroying an rclpy action server while
        # the executor spins can crash the process, so a failed robot stays registered and
        # the world rejects anything new sent to it.
        self.status_pubs, self.odom_pubs, self.servers = {}, {}, []
        for name in self.world.robots:
            self.status_pubs[name] = self.create_publisher(RobotStatus, f'/{name}/status', 10)
            self.odom_pubs[name] = self.create_publisher(Odometry, f'/{name}/odom', 10)
            self.servers.append(
                ActionServer(self, Navigate, f'/{name}/navigate',
                             execute_callback=lambda gh, n=name: self.execute_nav(gh, n),
                             goal_callback=lambda goal, n=name: self.accept_nav(goal, n),
                             cancel_callback=lambda _: CancelResponse.ACCEPT,
                             callback_group=calls))
            for op in ('load', 'unload'):
                self.create_service(
                    CargoOp, f'/{name}/{op}',
                    lambda req, res, n=name, o=op: self.cargo(req, res, n, o),
                    callback_group=calls)

        self.step_timer = self.create_timer(self.dt / rtf, self.step,
                                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f'scenario "{self.scenario.name}": {len(self.world.robots)} robots, '
            f'{len(self.scenario.jobs)} jobs, {self.scenario.duration_s:.0f} s, '
            f'real-time factor {rtf}')

    def _ticks(self, rate_hz):
        return max(1, round(self.sim_rate / rate_hz))

    # ----------------------------------------------------------------------------------------
    # Simulation loop
    # ----------------------------------------------------------------------------------------

    def step(self):
        if self.stopping:
            return
        with self.lock:
            events = self.world.step(self.dt)
            self.tick += 1
            stamp = to_time(self.world.t)
            self.clock_pub.publish(Clock(clock=stamp))
            for event in events:
                self.on_event(event, stamp)
            if self.tick % self.odom_every == 0:
                self.publish_odom(stamp)
            if self.tick % self.status_every == 0:
                self.publish_status(stamp)
            if self.tick % self.marker_every == 0:
                self.robot_markers_pub.publish(markers.robot_markers(self.world, stamp))
            if self.world.map_published and self.tick % round(self.sim_rate) == 0:
                # Also once a second, so RViz shows the map again after its Reset button.
                self.map_markers_pub.publish(markers.map_markers(self.world, stamp))

    def on_event(self, event, stamp):
        kind = event[0]
        if kind == 'map':
            self.publish_map(stamp)
        elif kind == 'board_up':
            self.job_board = JobBoard()
            if self.executor_ref is not None:
                self.executor_ref.add_node(self.job_board)
            self.get_logger().info('job board is up')
        elif kind == 'job':
            self.job_board.publish_job(event[1])
        elif kind == 'nav_done':
            _, name, status, message, node = event
            self._complete(self.nav_pending, name, (status, message, node))
        elif kind == 'cargo_done':
            _, name, op, ok, message, job_id = event
            self._complete(self.cargo_pending, name, (ok, message))
        elif kind == 'delivered':
            _, name, job_id = event
            self.job_board.publish_done(job_id)
            self.emit(stamp, FleetEvent.DELIVERED, [name], job_id)
        elif kind == 'collision':
            self.get_logger().warn(f'COLLISION between {event[1][0]} and {event[1][1]}')
            self.emit(stamp, FleetEvent.COLLISION, event[1], '')
        elif kind == 'fault':
            self.get_logger().warn(f'{event[1]} has failed')
            self.emit(stamp, FleetEvent.ROBOT_FAULT, [event[1]], '')
        elif kind == 'battery_empty':
            self.get_logger().warn(f'{event[1]} ran out of battery')
            self.emit(stamp, FleetEvent.BATTERY_EMPTY, [event[1]], '')

    @staticmethod
    def _complete(table, name, result):
        pending = table.pop(name, None)
        if pending is not None:
            pending.result = result
            pending.done.set()

    def emit(self, stamp, kind, robots, detail):
        if self.publish_events:
            self.events_pub.publish(FleetEvent(stamp=stamp, kind=kind, robots=robots,
                                               detail=detail))

    # ----------------------------------------------------------------------------------------
    # Publishing
    # ----------------------------------------------------------------------------------------

    def publish_map(self, stamp):
        w = self.world
        msg = MapGraph(version=w.map_version, robots=sorted(w.robots))
        msg.nodes = [MapNode(id=n.id, kind=n.kind, x=n.x, y=n.y)
                     for n in w.map.nodes.values()]
        msg.edges = [MapEdge(id=e.id, node_a=e.a, node_b=e.b, single_lane=e.single_lane,
                             closed=e.id in w.closed)
                     for e in w.map.edges.values()]
        self.map_pub.publish(msg)
        self.map_markers_pub.publish(markers.map_markers(w, stamp))

    def publish_status(self, stamp):
        for name, r in self.world.robots.items():
            if r.state == FAULT:
                continue
            msg = RobotStatus(robot=name, at_node=r.at_node, carrying_job=r.carrying,
                              battery=float(max(0.0, r.battery)))
            msg.header.stamp = stamp
            msg.header.frame_id = 'map'
            self.status_pubs[name].publish(msg)

    def publish_odom(self, stamp):
        transforms = []
        for name, r in self.world.robots.items():
            if r.state == FAULT:
                continue
            qz, qw = math.sin(r.theta / 2), math.cos(r.theta / 2)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'map'
            odom.child_frame_id = f'{name}/base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = r.x, r.y
            odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = r.v, r.w
            self.odom_pubs[name].publish(odom)

            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = odom.child_frame_id
            tf.transform.translation.x, tf.transform.translation.y = r.x, r.y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            transforms.append(tf)
        if transforms:
            self.tf.sendTransform(transforms)

    # ----------------------------------------------------------------------------------------
    # Robot interfaces (run on executor threads)
    # ----------------------------------------------------------------------------------------

    def accept_nav(self, goal, name):
        with self.lock:
            problem = self.world.check_navigation(name, list(goal.path))
            if problem is None and name in self.nav_pending:
                problem = 'robot is busy; cancel the active goal first'
            if problem is None:
                self.nav_pending[name] = Pending()
        if problem:
            self.get_logger().warn(f'{name}/navigate rejected {list(goal.path)}: {problem}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute_nav(self, goal_handle, name):
        path = list(goal_handle.request.path)
        with self.lock:
            pending = self.nav_pending[name]
            problem = self.world.start_navigation(name, path)
            if problem:
                self.nav_pending.pop(name, None)
                node = self.world.robots[name].node
        if problem:
            goal_handle.abort()
            return Navigate.Result(success=False, message=problem, final_node=node)

        next_feedback = 0.0
        while not pending.done.wait(WAIT_POLL_S):
            if self.stopping:
                return self._end_goal(goal_handle, 'abort', Navigate.Result(
                    success=False, message='simulator shutting down'))
            with self.lock:
                if self.world.robots[name].state == FAULT:
                    continue  # a failed robot never answers
                if goal_handle.is_cancel_requested:
                    self.world.request_cancel(name)
                index, remaining = self.world.nav_feedback(name)
                now = self.world.t
            if now >= next_feedback:
                # Schedule from the previous target, not from now: polls do not line up with
                # the period, and rounding up every time would stretch it (0.32 s at RTF 8).
                next_feedback = max(next_feedback + FEEDBACK_PERIOD_S, now)
                goal_handle.publish_feedback(
                    Navigate.Feedback(next_index=index, distance_remaining=remaining))

        status, message, node = pending.result
        result = Navigate.Result(success=status == 'succeeded', message=message,
                                 final_node=node)
        return self._end_goal(goal_handle, {'succeeded': 'succeed', 'canceled': 'canceled'}
                              .get(status, 'abort'), result)

    @staticmethod
    def _end_goal(goal_handle, transition, result):
        try:
            getattr(goal_handle, transition)()
        except Exception:  # the context may already be shut down
            pass
        return result

    def cargo(self, request, response, name, op):
        with self.lock:
            if name in self.cargo_pending:
                problem = 'robot is busy'
            else:
                problem = self.world.start_cargo(name, op, request.job_id)
            if problem is None:
                pending = self.cargo_pending[name] = Pending()
        if problem:
            response.success, response.message = False, problem
            return response
        while not pending.done.wait(WAIT_POLL_S):
            if self.stopping:
                response.success, response.message = False, 'simulator shutting down'
                return response
        response.success, response.message = pending.result
        return response


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # We handle SIGINT/SIGTERM ourselves: rclpy's handler would invalidate the context before
    # the simulation step and waiting callbacks have stopped, and they would publish into it.
    # Installing handlers explicitly also overrides an inherited "ignore SIGINT" (background
    # jobs of non-interactive shells), so the simulator always stops when asked.
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SimNode()
    executor = MultiThreadedExecutor(num_threads=4 + 3 * len(node.world.robots))
    node.executor_ref = executor
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Stop stepping, let waiting callbacks see `stopping` and return, then tear down.
        # A second Ctrl-C (terminal + ros2 launch both send one) must not interrupt that.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stopping = True
        node.step_timer.cancel()
        executor.shutdown()
        if node.job_board is not None:
            node.job_board.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
