"""/coordinator: hands out jobs, reserves the map, keeps the fleet charged, survives failures.

Starting code for Part A. Read the design brief in EXAM_SPEC §4.2 first: this file follows its
decisions, which are simple and safe but not fast. Everything marked TODO is yours. You may
change any other line too, and improve the design once it works; you are responsible for all
of it.

- One node, one single-threaded executor, and nothing ever blocks. Every robot call is
  async (robot.py); its callback updates the plan.
- `_tick` runs on a timer. It looks at the state and sends each idle robot at most one
  request (`step`).
- Traffic: node reservations (`self.held`). A robot holds the node it stands on, and reserves
  its whole path before it leaves. Nodes behind it are freed as feedback shows it has passed
  them. No node is ever held by two robots.
"""
import json
import os

import rclpy
from fleet_interfaces.msg import Job, MapGraph
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header, String

from . import state as statefile
from .graph import Graph
from .robot import RobotHandle

MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
JOBS_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVIDENCE_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)


class Coordinator(Node):
    def __init__(self):
        super().__init__('coordinator')
        p = self.declare_parameter
        self.tick_period = p('tick_period_s', 0.2).value
        self.status_timeout = p('status_timeout_s', 1.5).value
        heartbeat_period = p('heartbeat_period_s', 0.5).value
        state_dir = p('state_dir', '/tmp/fleet_coordinator').value
        # TODO: your own parameters (declare them here AND put them in params/coordinator.yaml)

        self.graph = None    # Graph, latest version
        self.robots = {}     # robot name -> RobotHandle
        self.jobs = {}       # job id -> Job msg (every job ever announced)
        self.done = set()    # delivered job ids
        self.held = {}       # node id -> robot name (traffic reservations)

        # State file: survives a SIGKILL, so the restarted coordinator can continue the plan.
        # FLEET_RUN_ID is set by exam_launch.py, once per launch.
        self.run_id = os.environ.get('FLEET_RUN_ID', 'manual')
        self.state_path = statefile.state_path(state_dir, self.run_id)
        self.saved = statefile.load(self.state_path)  # applied once the map names the robots
        self.boots = (self.saved or {}).get('boots', 0) + 1
        self.last_saved_text = None

        self.create_subscription(MapGraph, '/map_graph', self._on_map, MAP_QOS)
        self.create_subscription(Job, '/jobs', self._on_job, JOBS_QOS)
        self.create_subscription(String, '/jobs/done', self._on_done, JOBS_QOS)
        self.heartbeat_pub = self.create_publisher(Header, '/coordinator/heartbeat', EVIDENCE_QOS)
        self.command_pub = self.create_publisher(String, '/coordinator/commands', EVIDENCE_QOS)
        self.create_timer(self.tick_period, self._tick)
        self.create_timer(heartbeat_period, self._heartbeat)
        self.get_logger().info(
            f'coordinator up (run {self.run_id}, boot {self.boots}, '
            f'{"restoring saved state" if self.saved else "fresh start"}), waiting for /map_graph')

    def now(self):
        """Current time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    # inputs --------------------------------------------------------------------------------
    def _on_map(self, msg):
        if self.graph is not None and msg.version <= self.graph.version:
            return
        self.graph = Graph.from_msg(msg)
        for name in self.graph.robots:
            if name not in self.robots:
                self.robots[name] = RobotHandle(self, name)
        self.get_logger().info(
            f'map v{msg.version}: {len(msg.nodes)} nodes, robots {self.graph.robots}')
        if self.saved is not None:
            self._restore(self.saved)
            self.saved = None
        # TODO (Task 3): an edge closed or opened. Does anything you planned depend on it?

    def _on_job(self, msg):
        if msg.id not in self.jobs:
            self.jobs[msg.id] = msg
            self.get_logger().info(
                f'job {msg.id}: {msg.pickup} -> {msg.dropoff} priority {msg.priority}')

    def _on_done(self, msg):
        self.done.add(msg.data)

    def open_jobs(self):
        return [j for j in self.jobs.values() if j.id not in self.done]

    def alive(self):
        return [r for r in self.robots.values() if not r.failed]

    # evidence ------------------------------------------------------------------------------
    def _heartbeat(self):
        """Published on a timer: a gap in /coordinator/heartbeat is a coordinator that was
        down. frame_id tells the boots apart."""
        self.heartbeat_pub.publish(Header(stamp=self.get_clock().now().to_msg(),
                                          frame_id=f'{self.run_id}/{self.boots}'))

    def _record(self, robot, cmd, arg):
        """Publish one message per command sent to a robot, for your rosbag. Call it right
        before every navigate / load / unload you send."""
        self.command_pub.publish(String(data=json.dumps(
            {'t': round(self.now(), 3), 'boot': self.boots, 'robot': robot and robot.name,
             'cmd': cmd, 'arg': arg})))

    # persistence ---------------------------------------------------------------------------
    def _save(self):
        """Write the state file if the snapshot changed. Call it before every command you send
        (a kill right after the command must not leave the next coordinator unaware of it);
        _tick also calls it at the end of every tick."""
        text = json.dumps(self._snapshot(), sort_keys=True)
        if text == self.last_saved_text:
            return
        try:
            statefile.save(self.state_path, json.loads(text))
            self.last_saved_text = text
        except OSError as e:
            self.get_logger().error(f'cannot save state to {self.state_path}: {e}')

    def _snapshot(self):
        """TODO (Task 3): everything the next coordinator needs to continue, as a JSON-able
        dict. statefile.job_to_dict() converts a Job msg."""
        return {'boots': self.boots}

    def _restore(self, data):
        """TODO (Task 3): rebuild the plan from a dict that _snapshot() returned. Called once,
        when the first map arrives (the robots exist by then). The world may have moved on
        since the snapshot was written: what can you trust?"""
        self.get_logger().info(f'saved state found (boot {data.get("boots")}), not used yet')

    # traffic -------------------------------------------------------------------------------
    def _hold(self, robot, nodes):
        for n in nodes:
            owner = self.held.get(n)
            if owner is not None and owner != robot.name:
                # Should never happen: two robots may be about to touch. Make it loud.
                self.get_logger().error(f'{robot.name} takes {n}, which {owner} holds')
            self.held[n] = robot.name

    def _free(self, robot, nodes):
        for n in nodes:
            if self.held.get(n) == robot.name:
                del self.held[n]

    def _held_by(self, robot):
        return [n for n, owner in self.held.items() if owner == robot.name]

    # decision loop -------------------------------------------------------------------------
    def _tick(self):
        if self.graph is None or not self.robots or self.now() <= 0.0:
            return
        self._check_faults()
        for robot in self.alive():
            if robot.ready() and not robot.busy:
                self.step(robot)
        self._save()

    def step(self, robot):
        """TODO (Task 1, then Task 2): decide what this idle robot does next and send at most
        one request: robot.navigate(...) via self._go, or robot.cargo('load' | 'unload', ...).
        Called every tick for each robot that is ready and has no request in flight.

        A robot's day: take a job (Task 2: urgent first, then the nearest), drive to the
        pickup, load, drive to the dropoff, unload. Charge before the battery runs out.
        Callbacks only update the plan; the next tick sends the next request, so a failed
        request needs no special recovery path."""

    def _go(self, robot, target):
        """TODO (Task 2): reserve a free path from the robot's node to `target` and send it
        there; return False (and send nothing) if it has to wait. Before sending: _hold the
        path, _record and _save."""
        return False

    def _on_nav_progress(self, robot, path, passed):
        """TODO (Task 2): pass this to robot.navigate as on_progress. path[:passed] is behind
        the robot: free those nodes."""

    def _on_nav_done(self, robot, path, ok, message, final_node):
        """TODO (Task 1): the navigate ended (ok, or rejected / aborted, e.g. an edge closed).
        Update the plan and the reservations."""

    def _on_cargo_done(self, robot, op, ok, message):
        """TODO (Task 1): a load / unload answered. The failure messages are listed in
        EXAM_SPEC §3.2."""

    # faults --------------------------------------------------------------------------------
    def _check_faults(self):
        """TODO (Task 3): find robots that have failed (robot.status_age() tells you how long
        it has been silent), set robot.failed, and keep the nodes it blocks reserved forever:
        the node it stopped on, or both ends of the edge it stopped on."""


def main():
    rclpy.init()
    node = Coordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
