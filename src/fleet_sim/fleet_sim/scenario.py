"""Scenario files: loading, validation and job expansion.

Pure Python (no ROS imports) so the simulator, the job board and offline tools all read a
scenario the same way. The format is documented in scenarios/README.md.
"""
from __future__ import annotations

import math
import random
import re
from dataclasses import dataclass, field
from typing import Any

import yaml

FORMAT_VERSION = 1
NODE_KINDS = ('waypoint', 'pickup', 'dropoff', 'charger', 'home')
PRIORITIES = ('normal', 'urgent')
EVENT_TYPES = ('close_edge', 'open_edge', 'robot_fault')
FAULT_WHERE = ('anywhere', 'node', 'edge', 'single_lane_edge')
ROBOT_NAME = re.compile(r'^[a-z][a-z0-9_]*$')


class ScenarioError(ValueError):
    """Raised with every problem found in a scenario file, not just the first."""

    def __init__(self, source: str, problems: list[str]):
        self.problems = problems
        lines = '\n'.join(f'  - {p}' for p in problems)
        super().__init__(f'{source}: {len(problems)} problem(s)\n{lines}')


# --------------------------------------------------------------------------------------------
# Data model
# --------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Node:
    id: str
    kind: str
    x: float
    y: float


@dataclass(frozen=True)
class Edge:
    id: str
    a: str
    b: str
    single_lane: bool
    closed: bool


@dataclass(frozen=True)
class MapSpec:
    bounds: tuple[float, float, float, float]  # x_min, x_max, y_min, y_max
    nodes: dict[str, Node]
    edges: dict[str, Edge]

    def nodes_of_kind(self, kind: str) -> list[str]:
        return sorted(n.id for n in self.nodes.values() if n.kind == kind)

    def edge_length(self, edge_id: str) -> float:
        e = self.edges[edge_id]
        a, b = self.nodes[e.a], self.nodes[e.b]
        return math.hypot(b.x - a.x, b.y - a.y)


@dataclass(frozen=True)
class Robot:
    name: str
    home: str
    battery: float


@dataclass(frozen=True)
class RobotModel:
    radius: float = 0.15
    collision_distance: float = 0.30
    max_speed: float = 0.5
    max_accel: float = 0.5
    max_yaw_rate: float = 2.0
    lane_offset: float = 0.2
    battery_per_meter: float = 0.01
    charge_per_second: float = 0.02


@dataclass(frozen=True)
class CargoTiming:
    min_s: float = 1.5
    max_s: float = 2.5
    fail_prob: float = 0.0


@dataclass(frozen=True)
class Job:
    id: str
    at_s: float        # sim time the job is published
    pickup: str
    dropoff: str
    priority: str
    deadline_s: float  # absolute sim time


@dataclass(frozen=True)
class JobGenerator:
    start_s: float
    until_s: float
    mean_interval_s: float
    urgent_prob: float
    deadline_s: float          # relative to the job's arrival
    pickups: tuple[str, ...]   # empty = every pickup node
    dropoffs: tuple[str, ...]  # empty = every dropoff node


@dataclass(frozen=True)
class Event:
    at_s: float
    type: str
    edge: str = ''
    robot: str = ''            # robot name, or "any" for robot_fault
    where: str = 'anywhere'    # robot_fault only: wait until the robot is here


@dataclass(frozen=True)
class Startup:
    map_delay_s: float = 0.0
    job_board_delay_s: float = 0.0


@dataclass(frozen=True)
class Scenario:
    name: str
    seed: int
    duration_s: float
    map: MapSpec
    robots: tuple[Robot, ...]
    robot_model: RobotModel
    load: CargoTiming
    unload: CargoTiming
    jobs: tuple[Job, ...]      # explicit jobs and generated jobs, sorted by arrival
    events: tuple[Event, ...]  # sorted by time
    startup: Startup
    harness: dict[str, Any] = field(default_factory=dict)  # ignored by fleet_sim

    def rng(self, stream: str) -> random.Random:
        """Independent, reproducible random stream (e.g. 'cargo', 'faults')."""
        return random.Random(f'{self.seed}:{stream}')


# --------------------------------------------------------------------------------------------
# Loading
# --------------------------------------------------------------------------------------------

def load_scenario(path: str) -> Scenario:
    with open(path, encoding='utf-8') as f:
        try:
            data = yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ScenarioError(path, [f'invalid YAML: {exc}']) from None
    return parse_scenario(data, source=path)


def parse_scenario(data: Any, source: str = '<scenario>') -> Scenario:
    p = _Parser()
    scenario = p.scenario(data)
    if p.problems:
        raise ScenarioError(source, p.problems)
    return scenario


class _Parser:
    """Reads the raw YAML tree, collecting every problem with its path."""

    def __init__(self):
        self.problems: list[str] = []

    def err(self, where: str, msg: str):
        self.problems.append(f'{where}: {msg}')

    # -- primitive readers -------------------------------------------------------------------

    def mapping(self, d, where, required=(), optional=()):
        if not isinstance(d, dict):
            self.err(where, f'expected a mapping, got {type(d).__name__}')
            return None
        allowed = set(required) | set(optional)
        for k in d:
            if k not in allowed:
                self.err(where, f'unknown key "{k}"')
        for k in required:
            if k not in d:
                self.err(where, f'missing key "{k}"')
        return d

    def seq(self, v, where):
        if not isinstance(v, list):
            self.err(where, f'expected a list, got {type(v).__name__}')
            return []
        return v

    def num(self, d, key, where, default=None, lo=None, hi=None):
        v = d.get(key, default)
        if v is None:
            return default
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            self.err(f'{where}.{key}', f'expected a number, got {v!r}')
            return default
        if lo is not None and v < lo:
            self.err(f'{where}.{key}', f'must be >= {lo}, got {v}')
        if hi is not None and v > hi:
            self.err(f'{where}.{key}', f'must be <= {hi}, got {v}')
        return float(v)

    def text(self, d, key, where, default=None, choices=None):
        v = d.get(key)
        if v is None:
            return default
        if not isinstance(v, str) or not v:
            self.err(f'{where}.{key}', f'expected a non-empty string, got {v!r}')
            return default
        if choices is not None and v not in choices:
            self.err(f'{where}.{key}', f'must be one of {", ".join(choices)}, got "{v}"')
        return v

    def flag(self, d, key, where, default=False):
        v = d.get(key, default)
        if not isinstance(v, bool):
            self.err(f'{where}.{key}', f'expected true/false, got {v!r}')
            return default
        return v

    # -- sections ----------------------------------------------------------------------------

    def scenario(self, data) -> Scenario | None:
        d = self.mapping(
            data, 'scenario',
            required=('format_version', 'name', 'seed', 'duration_s', 'map', 'robots'),
            optional=('robot_model', 'cargo', 'jobs', 'events', 'startup', 'harness'))
        if d is None:
            return None
        if d.get('format_version') != FORMAT_VERSION:
            self.err('format_version', f'must be {FORMAT_VERSION}, got {d.get("format_version")!r}')
        name = self.text(d, 'name', 'scenario', default='')
        seed = d.get('seed', 0)
        if isinstance(seed, bool) or not isinstance(seed, int):
            self.err('seed', f'expected an integer, got {seed!r}')
            seed = 0
        duration = self.num(d, 'duration_s', 'scenario', default=0.0, lo=1.0)

        model = self.robot_model(d.get('robot_model', {}))
        map_spec = self.map(d.get('map'), model)
        robots = self.robots(d.get('robots'), map_spec)
        load, unload = self.cargo(d.get('cargo', {}))
        jobs = self.jobs(d.get('jobs', {}), map_spec, duration, seed)
        events = self.events(d.get('events', []), map_spec, robots, duration)
        startup = self.startup(d.get('startup', {}))
        harness = d.get('harness', {})
        if not isinstance(harness, dict):
            self.err('harness', 'expected a mapping')
            harness = {}

        if map_spec is not None and not map_spec.nodes_of_kind('charger'):
            self.err('map.nodes', 'needs at least one "charger" node')
        if map_spec is None:
            return None
        return Scenario(name=name, seed=seed, duration_s=duration, map=map_spec,
                        robots=tuple(robots), robot_model=model, load=load, unload=unload,
                        jobs=tuple(jobs), events=tuple(events), startup=startup,
                        harness=harness)

    def robot_model(self, raw) -> RobotModel:
        defaults = RobotModel()
        names = tuple(RobotModel.__dataclass_fields__)
        d = self.mapping(raw, 'robot_model', optional=names)
        if d is None:
            return defaults
        values = {k: self.num(d, k, 'robot_model', default=getattr(defaults, k), lo=0.0)
                  for k in names}
        model = RobotModel(**values)
        if model.collision_distance < 2 * model.radius:
            self.err('robot_model.collision_distance', 'must be at least 2 * radius')
        if model.max_speed <= 0 or model.max_accel <= 0:
            self.err('robot_model', 'max_speed and max_accel must be > 0')
        return model

    def map(self, raw, model: RobotModel) -> MapSpec | None:
        d = self.mapping(raw, 'map', required=('bounds', 'nodes', 'edges'))
        if d is None:
            return None

        bounds = (0.0, 0.0, 0.0, 0.0)
        b = self.mapping(d.get('bounds'), 'map.bounds', required=('x', 'y'))
        if b is not None:
            xs, ys = b.get('x'), b.get('y')
            if (isinstance(xs, list) and len(xs) == 2 and isinstance(ys, list) and len(ys) == 2
                    and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                            for v in xs + ys)
                    and xs[0] < xs[1] and ys[0] < ys[1]):
                bounds = (float(xs[0]), float(xs[1]), float(ys[0]), float(ys[1]))
            else:
                self.err('map.bounds', 'x and y must be [min, max] with min < max')

        nodes: dict[str, Node] = {}
        for i, raw_node in enumerate(self.seq(d.get('nodes'), 'map.nodes')):
            where = f'map.nodes[{i}]'
            n = self.mapping(raw_node, where, required=('id', 'kind', 'x', 'y'))
            if n is None:
                continue
            node_id = self.text(n, 'id', where)
            kind = self.text(n, 'kind', where, choices=NODE_KINDS)
            x, y = self.num(n, 'x', where), self.num(n, 'y', where)
            if None in (node_id, kind, x, y):
                continue
            if node_id in nodes:
                self.err(where, f'duplicate node id "{node_id}"')
                continue
            if not (bounds[0] + model.radius <= x <= bounds[1] - model.radius
                    and bounds[2] + model.radius <= y <= bounds[3] - model.radius):
                self.err(where, f'node "{node_id}" ({x}, {y}) is outside map.bounds')
            nodes[node_id] = Node(node_id, kind, x, y)

        edges: dict[str, Edge] = {}
        pairs: set[frozenset] = set()
        for i, raw_edge in enumerate(self.seq(d.get('edges'), 'map.edges')):
            where = f'map.edges[{i}]'
            e = self.mapping(raw_edge, where, required=('a', 'b'),
                             optional=('id', 'single_lane', 'closed'))
            if e is None:
                continue
            a, b_ = self.text(e, 'a', where), self.text(e, 'b', where)
            if a is None or b_ is None:
                continue
            edge_id = self.text(e, 'id', where, default=f'{a}-{b_}')
            for end in (a, b_):
                if end not in nodes:
                    self.err(where, f'unknown node "{end}"')
            if a == b_:
                self.err(where, f'edge "{edge_id}" connects "{a}" to itself')
            pair = frozenset((a, b_))
            if pair in pairs:
                self.err(where, f'duplicate edge between "{a}" and "{b_}"')
            if edge_id in edges:
                self.err(where, f'duplicate edge id "{edge_id}"')
            pairs.add(pair)
            edges[edge_id] = Edge(edge_id, a, b_,
                                  self.flag(e, 'single_lane', where),
                                  self.flag(e, 'closed', where))

        spec = MapSpec(bounds, nodes, edges)
        if not any(p.startswith('map.') for p in self.problems):
            self.check_geometry(spec, model)
            self.check_connected(spec)
        return spec

    def check_geometry(self, spec: MapSpec, model: RobotModel):
        """Make sure robots that obey the resource rules can never touch each other."""
        node_gap = 2 * model.collision_distance
        node_edge_gap = model.collision_distance + model.lane_offset
        edge_edge_gap = model.collision_distance + 2 * model.lane_offset
        nodes = list(spec.nodes.values())
        edges = list(spec.edges.values())

        for i, n1 in enumerate(nodes):
            for n2 in nodes[i + 1:]:
                d = math.hypot(n1.x - n2.x, n1.y - n2.y)
                if d < node_gap:
                    self.err('map', f'nodes "{n1.id}" and "{n2.id}" are {d:.2f} m apart '
                                    f'(min {node_gap:.2f})')
        for e in edges:
            a, b = spec.nodes[e.a], spec.nodes[e.b]
            for n in nodes:
                if n.id in (e.a, e.b):
                    continue
                d = _point_segment(n.x, n.y, a.x, a.y, b.x, b.y)
                if d < node_edge_gap:
                    self.err('map', f'node "{n.id}" is {d:.2f} m from edge "{e.id}" '
                                    f'(min {node_edge_gap:.2f})')
        for i, e1 in enumerate(edges):
            for e2 in edges[i + 1:]:
                if {e1.a, e1.b} & {e2.a, e2.b}:
                    continue  # not checked: in the safe scheme (scenarios/README.md) a robot
                    # holds both end nodes, so two robots are never on edges that share one
                p = [spec.nodes[k] for k in (e1.a, e1.b, e2.a, e2.b)]
                d = _segment_segment(p[0].x, p[0].y, p[1].x, p[1].y,
                                     p[2].x, p[2].y, p[3].x, p[3].y)
                if d < edge_edge_gap:
                    self.err('map', f'edges "{e1.id}" and "{e2.id}" are {d:.2f} m apart '
                                    f'(min {edge_edge_gap:.2f})')

    def check_connected(self, spec: MapSpec):
        if not spec.nodes:
            self.err('map.nodes', 'map has no nodes')
            return
        adjacency: dict[str, set[str]] = {n: set() for n in spec.nodes}
        for e in spec.edges.values():
            if not e.closed:
                adjacency[e.a].add(e.b)
                adjacency[e.b].add(e.a)
        start = next(iter(spec.nodes))
        seen, stack = {start}, [start]
        while stack:
            for nxt in adjacency[stack.pop()] - seen:
                seen.add(nxt)
                stack.append(nxt)
        missing = sorted(set(spec.nodes) - seen)
        if missing:
            self.err('map', f'not connected over open edges; unreachable from "{start}": '
                            f'{", ".join(missing)}')

    def robots(self, raw, spec: MapSpec | None) -> list[Robot]:
        robots: list[Robot] = []
        homes: set[str] = set()
        items = self.seq(raw, 'robots')
        if not items:
            self.err('robots', 'needs at least one robot')
        for i, raw_robot in enumerate(items):
            where = f'robots[{i}]'
            r = self.mapping(raw_robot, where, required=('name', 'home'), optional=('battery',))
            if r is None:
                continue
            name = self.text(r, 'name', where)
            home = self.text(r, 'home', where)
            battery = self.num(r, 'battery', where, default=1.0, lo=0.0, hi=1.0)
            if name is None or home is None:
                continue
            if not ROBOT_NAME.match(name):
                self.err(where, f'robot name "{name}" must match {ROBOT_NAME.pattern}')
            if any(rb.name == name for rb in robots):
                self.err(where, f'duplicate robot name "{name}"')
            if spec is not None:
                node = spec.nodes.get(home)
                if node is None:
                    self.err(where, f'unknown home node "{home}"')
                elif node.kind != 'home':
                    self.err(where, f'home "{home}" is a {node.kind} node, not a home node')
            if home in homes:
                self.err(where, f'home "{home}" is shared with another robot')
            homes.add(home)
            robots.append(Robot(name, home, battery))
        return robots

    def cargo(self, raw) -> tuple[CargoTiming, CargoTiming]:
        d = self.mapping(raw, 'cargo', optional=('load', 'unload'))
        if d is None:
            return CargoTiming(), CargoTiming()
        return self.cargo_timing(d.get('load', {}), 'cargo.load'), \
            self.cargo_timing(d.get('unload', {}), 'cargo.unload')

    def cargo_timing(self, raw, where) -> CargoTiming:
        defaults = CargoTiming()
        d = self.mapping(raw, where, optional=('min_s', 'max_s', 'fail_prob'))
        if d is None:
            return defaults
        timing = CargoTiming(self.num(d, 'min_s', where, defaults.min_s, lo=0.0),
                             self.num(d, 'max_s', where, defaults.max_s, lo=0.0),
                             self.num(d, 'fail_prob', where, defaults.fail_prob, lo=0.0, hi=1.0))
        if timing.max_s < timing.min_s:
            self.err(where, 'max_s must be >= min_s')
        return timing

    def jobs(self, raw, spec: MapSpec | None, duration: float, seed: int) -> list[Job]:
        d = self.mapping(raw, 'jobs', optional=('list', 'generator'))
        if d is None or spec is None:
            return []
        jobs: list[Job] = []
        for i, raw_job in enumerate(self.seq(d.get('list', []), 'jobs.list')):
            where = f'jobs.list[{i}]'
            j = self.mapping(raw_job, where, required=('id', 'at_s', 'pickup', 'dropoff'),
                             optional=('priority', 'deadline_s'))
            if j is None:
                continue
            at = self.num(j, 'at_s', where, default=0.0, lo=0.0, hi=duration)
            job = Job(id=self.text(j, 'id', where, default=''),
                      at_s=at,
                      pickup=self.text(j, 'pickup', where, default=''),
                      dropoff=self.text(j, 'dropoff', where, default=''),
                      priority=self.text(j, 'priority', where, 'normal', choices=PRIORITIES),
                      deadline_s=at + self.num(j, 'deadline_s', where, default=300.0, lo=1.0))
            self.check_job_nodes(job, spec, where)
            jobs.append(job)

        if 'generator' in d:
            gen = self.generator(d['generator'], spec, duration)
            if gen is not None:
                jobs.extend(expand_generator(gen, random.Random(f'{seed}:jobs')))

        ids = [j.id for j in jobs]
        for dup in sorted({i for i in ids if ids.count(i) > 1}):
            self.err('jobs', f'duplicate job id "{dup}"')
        return sorted(jobs, key=lambda j: (j.at_s, j.id))

    def check_job_nodes(self, job: Job, spec: MapSpec, where: str):
        for key, kind in (('pickup', 'pickup'), ('dropoff', 'dropoff')):
            node_id = getattr(job, key)
            node = spec.nodes.get(node_id)
            if node is None:
                self.err(where, f'unknown {key} node "{node_id}"')
            elif node.kind != kind:
                self.err(where, f'{key} "{node_id}" is a {node.kind} node')

    def generator(self, raw, spec: MapSpec, duration: float) -> JobGenerator | None:
        where = 'jobs.generator'
        d = self.mapping(raw, where, required=('mean_interval_s',),
                         optional=('start_s', 'until_s', 'urgent_prob', 'deadline_s',
                                   'pickups', 'dropoffs'))
        if d is None:
            return None
        node_lists = {}
        for key, kind in (('pickups', 'pickup'), ('dropoffs', 'dropoff')):
            ids = self.seq(d.get(key, []), f'{where}.{key}')
            for node_id in ids:
                node = spec.nodes.get(node_id)
                if node is None or node.kind != kind:
                    self.err(f'{where}.{key}', f'"{node_id}" is not a {kind} node')
            node_lists[key] = tuple(ids) or tuple(spec.nodes_of_kind(kind))
            if not node_lists[key]:
                self.err(where, f'map has no {kind} nodes to generate jobs from')
        gen = JobGenerator(
            start_s=self.num(d, 'start_s', where, 0.0, lo=0.0, hi=duration),
            until_s=self.num(d, 'until_s', where, duration, lo=0.0, hi=duration),
            mean_interval_s=self.num(d, 'mean_interval_s', where, 1.0, lo=0.1),
            urgent_prob=self.num(d, 'urgent_prob', where, 0.0, lo=0.0, hi=1.0),
            deadline_s=self.num(d, 'deadline_s', where, 300.0, lo=1.0),
            pickups=node_lists['pickups'], dropoffs=node_lists['dropoffs'])
        if gen.until_s < gen.start_s:
            self.err(where, 'until_s must be >= start_s')
        return gen

    def events(self, raw, spec: MapSpec | None, robots: list[Robot],
               duration: float) -> list[Event]:
        events: list[Event] = []
        names = {r.name for r in robots}
        for i, raw_event in enumerate(self.seq(raw, 'events')):
            where = f'events[{i}]'
            e = self.mapping(raw_event, where, required=('at_s', 'type'),
                             optional=('edge', 'robot', 'where'))
            if e is None:
                continue
            kind = self.text(e, 'type', where, choices=EVENT_TYPES)
            at = self.num(e, 'at_s', where, default=0.0, lo=0.0, hi=duration)
            event = Event(at_s=at, type=kind or '',
                          edge=self.text(e, 'edge', where, default=''),
                          robot=self.text(e, 'robot', where, default=''),
                          where=self.text(e, 'where', where, 'anywhere', choices=FAULT_WHERE))
            if kind in ('close_edge', 'open_edge'):
                if spec is not None and event.edge not in spec.edges:
                    self.err(where, f'unknown edge "{event.edge}"')
                if 'robot' in e or 'where' in e:
                    self.err(where, f'"{kind}" takes only at_s and edge')
            elif kind == 'robot_fault':
                if event.robot != 'any' and event.robot not in names:
                    self.err(where, f'unknown robot "{event.robot}" (use a robot name or "any")')
                if 'edge' in e:
                    self.err(where, '"robot_fault" does not take an edge')
            events.append(event)
        return sorted(events, key=lambda ev: ev.at_s)

    def startup(self, raw) -> Startup:
        d = self.mapping(raw, 'startup', optional=('map_delay_s', 'job_board_delay_s'))
        if d is None:
            return Startup()
        return Startup(self.num(d, 'map_delay_s', 'startup', 0.0, lo=0.0),
                       self.num(d, 'job_board_delay_s', 'startup', 0.0, lo=0.0))


def expand_generator(gen: JobGenerator, rng: random.Random) -> list[Job]:
    """Turn a generator into a fixed job list. Same seed, same jobs."""
    jobs = []
    t = gen.start_s
    while True:
        t += rng.expovariate(1.0 / gen.mean_interval_s)
        if t > gen.until_s:
            return jobs
        urgent = rng.random() < gen.urgent_prob
        jobs.append(Job(id=f'G{len(jobs) + 1:03d}', at_s=round(t, 3),
                        pickup=rng.choice(gen.pickups), dropoff=rng.choice(gen.dropoffs),
                        priority='urgent' if urgent else 'normal',
                        deadline_s=round(t + gen.deadline_s, 3)))


# --------------------------------------------------------------------------------------------
# Geometry helpers
# --------------------------------------------------------------------------------------------

def _point_segment(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    t = 0.0 if length_sq == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _segments_cross(ax, ay, bx, by, cx, cy, dx, dy) -> bool:
    def orient(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)
    d1, d2 = orient(cx, cy, dx, dy, ax, ay), orient(cx, cy, dx, dy, bx, by)
    d3, d4 = orient(ax, ay, bx, by, cx, cy), orient(ax, ay, bx, by, dx, dy)
    return d1 * d2 < 0 and d3 * d4 < 0


def _segment_segment(ax, ay, bx, by, cx, cy, dx, dy) -> float:
    if _segments_cross(ax, ay, bx, by, cx, cy, dx, dy):
        return 0.0
    return min(_point_segment(ax, ay, cx, cy, dx, dy), _point_segment(bx, by, cx, cy, dx, dy),
               _point_segment(cx, cy, ax, ay, bx, by), _point_segment(dx, dy, ax, ay, bx, by))
