"""World model: robots, driver, cargo, battery, faults, collisions and the job timeline.

Pure Python (no ROS imports). sim_node.py wraps it in ROS interfaces; the tests drive it
directly. All times are sim seconds, all distances meters.

World.step() advances time and returns a list of events (tuples) for the ROS layer:

    ('map',)                                  map first available, or changed
    ('board_up',)                             the job board comes online
    ('job', Job)                              a job is published
    ('nav_done', robot, status, message, node)  status: succeeded | aborted | canceled
    ('cargo_done', robot, op, ok, message, job_id)
    ('delivered', robot, job_id)
    ('collision', [robot_a, robot_b])
    ('fault', robot)
    ('battery_empty', robot)
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from fleet_sim.scenario import Scenario

TURN_THRESHOLD = 0.15  # rad; smaller heading changes are driven through without stopping
LANE_RAMP = 0.25       # m; distance from a node over which robots merge into their lane
MIN_SPEED = 0.02       # m/s; floor so the approach to a stop always finishes
CONTACT_RESET = 0.05   # m; a collision is reported again only after separating this much

IDLE, NAVIGATING, CARGO, FAULT, FLAT = 'idle', 'navigating', 'cargo', 'fault', 'flat'


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class Nav:
    path: list[str]
    idx: int = 1          # index in path of the node being driven to
    phase: str = 'turn'   # 'turn' (in place at path[idx-1]) or 'drive' (along the edge)
    s: float = 0.0        # distance driven along the current edge
    cancel: bool = False


@dataclass
class CargoOp:
    op: str               # 'load' or 'unload'
    job_id: str
    done_at: float
    ok: bool


@dataclass
class RobotState:
    name: str
    node: str             # current node when stationary, last node passed while driving
    x: float
    y: float
    theta: float
    battery: float
    v: float = 0.0
    w: float = 0.0
    state: str = IDLE
    carrying: str = ''
    nav: Nav | None = None
    cargo: CargoOp | None = None
    odometer: float = 0.0
    stranded: bool = False  # stopped between nodes (battery ran out while driving)

    @property
    def alive(self) -> bool:
        return self.state not in (FAULT, FLAT)

    @property
    def at_node(self) -> str:
        """Node id when stopped at a node outside navigation, else ''."""
        return '' if self.nav is not None or self.stranded else self.node


class World:
    def __init__(self, scenario: Scenario):
        self.scenario = scenario
        self.model = scenario.robot_model
        self.map = scenario.map
        self.t = 0.0

        self.closed = {e.id for e in self.map.edges.values() if e.closed}
        self.edge_between = {frozenset((e.a, e.b)): e.id for e in self.map.edges.values()}
        self.map_version = 1
        self.map_published = False

        self.robots: dict[str, RobotState] = {}
        for r in scenario.robots:
            home = self.map.nodes[r.home]
            self.robots[r.name] = RobotState(r.name, r.home, home.x, home.y,
                                             self._initial_heading(r.home), r.battery)

        self.jobs = {j.id: j for j in scenario.jobs}
        self._job_queue = list(scenario.jobs)
        self.published: set[str] = set()
        self.loaded: dict[str, str] = {}  # job id -> robot
        self.delivered: set[str] = set()
        self.board_up = False

        self._timeline = list(scenario.events)
        self._armed_faults = []
        self._contacts: set[tuple[str, str]] = set()
        self._cargo_rng = scenario.rng('cargo')

    # ----------------------------------------------------------------------------------------
    # Commands (called by the ROS layer)
    # ----------------------------------------------------------------------------------------

    def check_navigation(self, name: str, path: list[str]) -> str | None:
        """Why this goal would be rejected, or None if it is acceptable."""
        r = self.robots[name]
        if r.state == FAULT:
            return 'robot not responding'
        if r.state == FLAT:
            return 'battery empty'
        if r.state != IDLE:
            return f'robot is busy ({r.state}); cancel the active goal first'
        if not path:
            return 'path is empty'
        if path[0] != r.node:
            return f'path[0] must be the current node "{r.node}", got "{path[0]}"'
        for a, b in zip(path, path[1:]):
            edge_id = self.edge_between.get(frozenset((a, b)))
            if edge_id is None or a == b:
                return f'no edge between "{a}" and "{b}"'
            if edge_id in self.closed:
                return f'edge "{edge_id}" is closed'
        return None

    def start_navigation(self, name: str, path: list[str]) -> str | None:
        problem = self.check_navigation(name, path)
        if problem is None:
            r = self.robots[name]
            r.state = NAVIGATING
            r.nav = Nav(list(path))
        return problem

    def request_cancel(self, name: str):
        nav = self.robots[name].nav
        if nav is not None:
            nav.cancel = True

    def nav_feedback(self, name: str) -> tuple[int, float]:
        """(index of the node being driven to, distance left to the end of the path)."""
        nav = self.robots[name].nav
        if nav is None or len(nav.path) < 2:
            return 0, 0.0
        remaining = self._edge_length(nav.path[nav.idx - 1], nav.path[nav.idx]) - nav.s
        for a, b in zip(nav.path[nav.idx:], nav.path[nav.idx + 1:]):
            remaining += self._edge_length(a, b)
        return nav.idx, max(0.0, remaining)

    def start_cargo(self, name: str, op: str, job_id: str) -> str | None:
        """Start a load or unload. Returns why it failed immediately, or None if started."""
        r = self.robots[name]
        if r.state == FAULT:
            return 'robot not responding'
        if r.state == FLAT:
            return 'battery empty'
        if r.state != IDLE:
            return f'robot is busy ({r.state})'
        job = self.jobs.get(job_id)
        if job is None or job_id not in self.published:
            return f'unknown job "{job_id}"'
        if op == 'load':
            if r.carrying:
                return f'already carrying job "{r.carrying}"'
            if job_id in self.delivered:
                return f'job "{job_id}" was already delivered'
            if job_id in self.loaded:
                return f'job "{job_id}" is already loaded on {self.loaded[job_id]}'
            if r.node != job.pickup:
                return f'not at the pickup node "{job.pickup}"'
            timing = self.scenario.load
        else:
            if r.carrying != job_id:
                return f'not carrying job "{job_id}"'
            if r.node != job.dropoff:
                return f'not at the dropoff node "{job.dropoff}"'
            timing = self.scenario.unload
        duration = self._cargo_rng.uniform(timing.min_s, timing.max_s)
        ok = self._cargo_rng.random() >= timing.fail_prob
        r.state = CARGO
        r.cargo = CargoOp(op, job_id, self.t + duration, ok)
        return None

    # ----------------------------------------------------------------------------------------
    # Simulation
    # ----------------------------------------------------------------------------------------

    def step(self, dt: float) -> list[tuple]:
        events: list[tuple] = []
        self.t += dt
        start = self.scenario.startup

        if not self.map_published and self.t >= start.map_delay_s:
            self.map_published = True
            events.append(('map',))
        if not self.board_up and self.t >= start.job_board_delay_s:
            self.board_up = True
            events.append(('board_up',))
        while self.board_up and self._job_queue and self._job_queue[0].at_s <= self.t:
            job = self._job_queue.pop(0)
            self.published.add(job.id)
            events.append(('job', job))

        while self._timeline and self._timeline[0].at_s <= self.t:
            ev = self._timeline.pop(0)
            if ev.type == 'robot_fault':
                self._armed_faults.append(ev)
            else:
                (self.closed.add if ev.type == 'close_edge' else self.closed.discard)(ev.edge)
                self.map_version += 1
                if self.map_published:
                    events.append(('map',))
        for ev in list(self._armed_faults):
            names = sorted(self.robots) if ev.robot == 'any' else [ev.robot]
            for name in names:
                r = self.robots[name]
                if r.alive and self._robot_is(r, ev.where):
                    self._fault(r, events)
                    self._armed_faults.remove(ev)
                    break

        for r in self.robots.values():
            self._update_robot(r, dt, events)
        self._check_collisions(events)
        return events

    def _robot_is(self, r: RobotState, where: str) -> bool:
        driving = r.nav is not None and r.nav.phase == 'drive'
        if where == 'node':
            return not driving
        if where == 'edge':
            return driving
        if where == 'single_lane_edge':
            return driving and self.map.edges[self._current_edge(r)].single_lane
        return True

    def _fault(self, r: RobotState, events: list):
        r.state = FAULT
        r.v = r.w = 0.0
        events.append(('fault', r.name))

    def _update_robot(self, r: RobotState, dt: float, events: list):
        if not r.alive:
            r.v = r.w = 0.0
        elif r.state == CARGO:
            if self.t >= r.cargo.done_at:
                self._finish_cargo(r, events)
        elif r.state == IDLE:
            r.v = r.w = 0.0
            if self.map.nodes[r.node].kind == 'charger':
                r.battery = min(1.0, r.battery + self.model.charge_per_second * dt)
        elif r.state == NAVIGATING:
            self._drive(r, dt, events)

    def _finish_cargo(self, r: RobotState, events: list):
        op = r.cargo
        r.cargo = None
        r.state = IDLE
        if not op.ok:
            events.append(('cargo_done', r.name, op.op, False, f'{op.op} failed, try again',
                           op.job_id))
            return
        if op.op == 'load':
            r.carrying = op.job_id
            self.loaded[op.job_id] = r.name
        else:
            r.carrying = ''
            self.loaded.pop(op.job_id, None)
            self.delivered.add(op.job_id)
        events.append(('cargo_done', r.name, op.op, True, '', op.job_id))
        if op.op == 'unload':
            events.append(('delivered', r.name, op.job_id))

    # -- driver ------------------------------------------------------------------------------

    def _drive(self, r: RobotState, dt: float, events: list):
        nav = r.nav
        if len(nav.path) == 1:
            self._finish_nav(r, 'succeeded', '', events)
            return
        if nav.phase == 'turn':
            self._turn(r, dt, events)
            return

        m = self.model
        v_stop = math.sqrt(2.0 * m.max_accel * self._stop_distance(r))
        r.v = min(r.v + m.max_accel * dt, max(MIN_SPEED, min(m.max_speed, v_stop)))
        r.w = 0.0
        ds = r.v * dt
        r.odometer += ds
        r.battery -= m.battery_per_meter * ds
        if r.battery <= 0.0:
            r.battery = 0.0
            self._place_on_edge(r)
            self._finish_nav(r, 'aborted', 'battery empty', events)
            r.state = FLAT
            r.stranded = True
            events.append(('battery_empty', r.name))
            return

        nav.s += ds
        while nav.s >= self._edge_length(nav.path[nav.idx - 1], nav.path[nav.idx]):
            leftover = nav.s - self._edge_length(nav.path[nav.idx - 1], nav.path[nav.idx])
            r.node = nav.path[nav.idx]
            stop = self._stop_reason(r)
            if stop is not None:
                node = self.map.nodes[r.node]
                r.x, r.y, r.v = node.x, node.y, 0.0
                status, message = stop
                if status == 'turn':
                    nav.idx += 1
                    nav.phase, nav.s = 'turn', 0.0
                else:
                    self._finish_nav(r, status, message, events)
                return
            nav.idx += 1
            nav.s = leftover
        self._place_on_edge(r)

    def _turn(self, r: RobotState, dt: float, events: list):
        nav = r.nav
        a, b = nav.path[nav.idx - 1], nav.path[nav.idx]
        if nav.cancel:
            self._finish_nav(r, 'canceled', 'canceled', events)
            return
        edge_id = self.edge_between[frozenset((a, b))]
        if edge_id in self.closed:
            self._finish_nav(r, 'aborted', f'edge "{edge_id}" is closed', events)
            return
        err = wrap(self._heading(a, b) - r.theta)
        step = self.model.max_yaw_rate * dt
        r.v = 0.0
        if abs(err) <= step:
            r.theta = self._heading(a, b)
            r.w = 0.0
            nav.phase, nav.s = 'drive', 0.0
        else:
            r.theta = wrap(r.theta + math.copysign(step, err))
            r.w = math.copysign(self.model.max_yaw_rate, err)

    def _stop_reason(self, r: RobotState) -> tuple[str, str] | None:
        """Why the robot must stop at path[idx] (it has just arrived there), if it must."""
        nav = r.nav
        i = nav.idx
        if i == len(nav.path) - 1:
            return ('canceled', 'canceled') if nav.cancel else ('succeeded', '')
        if nav.cancel:
            return 'canceled', 'canceled'
        edge_id = self.edge_between[frozenset((nav.path[i], nav.path[i + 1]))]
        if edge_id in self.closed:
            return 'aborted', f'edge "{edge_id}" is closed'
        if self._turn_angle(nav.path[i - 1], nav.path[i], nav.path[i + 1]) > TURN_THRESHOLD:
            return 'turn', ''
        return None

    def _stop_distance(self, r: RobotState) -> float:
        """Distance from the robot to the next node where it will stop."""
        nav = r.nav
        d = self._edge_length(nav.path[nav.idx - 1], nav.path[nav.idx]) - nav.s
        i = nav.idx
        while i < len(nav.path) - 1 and not nav.cancel:
            a, b, c = nav.path[i - 1], nav.path[i], nav.path[i + 1]
            if self.edge_between[frozenset((b, c))] in self.closed:
                break
            if self._turn_angle(a, b, c) > TURN_THRESHOLD:
                break
            d += self._edge_length(b, c)
            i += 1
        return max(0.0, d)

    def _finish_nav(self, r: RobotState, status: str, message: str, events: list):
        r.nav = None
        r.state = IDLE
        r.v = r.w = 0.0
        events.append(('nav_done', r.name, status, message, r.node))

    def _place_on_edge(self, r: RobotState):
        nav = r.nav
        a, b = self.map.nodes[nav.path[nav.idx - 1]], self.map.nodes[nav.path[nav.idx]]
        length = math.hypot(b.x - a.x, b.y - a.y)
        ux, uy = (b.x - a.x) / length, (b.y - a.y) / length
        s = min(nav.s, length)
        offset = 0.0
        if not self.map.edges[self._current_edge(r)].single_lane:
            offset = self.model.lane_offset * min(1.0, s / LANE_RAMP, (length - s) / LANE_RAMP)
        # keep right: the right-hand normal of (ux, uy) is (uy, -ux)
        r.x = a.x + ux * s + uy * offset
        r.y = a.y + uy * s - ux * offset
        r.theta = math.atan2(uy, ux)

    # -- collisions --------------------------------------------------------------------------

    def _check_collisions(self, events: list):
        names = sorted(self.robots)
        limit = self.model.collision_distance
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                ra, rb = self.robots[a], self.robots[b]
                d = math.hypot(ra.x - rb.x, ra.y - rb.y)
                if d < limit and (a, b) not in self._contacts:
                    self._contacts.add((a, b))
                    events.append(('collision', [a, b]))
                elif d > limit + CONTACT_RESET:
                    self._contacts.discard((a, b))

    # -- geometry ----------------------------------------------------------------------------

    def _current_edge(self, r: RobotState) -> str:
        return self.edge_between[frozenset((r.nav.path[r.nav.idx - 1], r.nav.path[r.nav.idx]))]

    def _edge_length(self, a: str, b: str) -> float:
        na, nb = self.map.nodes[a], self.map.nodes[b]
        return math.hypot(nb.x - na.x, nb.y - na.y)

    def _heading(self, a: str, b: str) -> float:
        na, nb = self.map.nodes[a], self.map.nodes[b]
        return math.atan2(nb.y - na.y, nb.x - na.x)

    def _turn_angle(self, a: str, b: str, c: str) -> float:
        return abs(wrap(self._heading(b, c) - self._heading(a, b)))

    def _initial_heading(self, node_id: str) -> float:
        neighbours = sorted(
            (e.b if e.a == node_id else e.a)
            for e in self.map.edges.values() if node_id in (e.a, e.b))
        return self._heading(node_id, neighbours[0]) if neighbours else 0.0
