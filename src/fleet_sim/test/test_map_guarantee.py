"""The map checker's promise (scenarios/README.md, "Map rules the checker enforces"), measured
with the real driver instead of argued: drive every edge both ways, record every position, and
check that robots following the safe scheme never come closer than collision_distance."""
import collections
import copy
import math
import os

import pytest

from fleet_sim.scenario import load_scenario, parse_scenario
from fleet_sim.world import World

DT = 0.02
SCENARIOS = os.path.join(os.path.dirname(__file__), '..', 'scenarios')


def shortest(spec, start, goal):
    prev, queue = {start: None}, collections.deque([start])
    while queue:
        n = queue.popleft()
        for e in spec.edges.values():
            if e.closed or n not in (e.a, e.b):
                continue
            m = e.b if n == e.a else e.a
            if m not in prev:
                prev[m] = n
                queue.append(m)
    path, n = [], goal
    while n is not None:
        path.append(n)
        n = prev[n]
    return path[::-1]


def trace(scenario, a, b):
    """Every position the driver puts a robot at while it drives the edge a -> b."""
    w = World(scenario)
    name = scenario.robots[0].name
    r = w.robots[name]
    path = shortest(scenario.map, r.node, a) + [b]
    assert w.start_navigation(name, path) is None
    points = []
    for _ in range(int(300 / DT)):
        w.step(DT)
        if r.nav is None:
            break
        if r.nav.idx == len(path) - 1:
            points.append((r.x, r.y))
    assert r.nav is None and r.node == b, f'did not finish {a} -> {b}'
    return points


def gap(p, q):
    return min(math.dist(x, y) for x in p for y in q)


def edge_points(scenario):
    return {e.id: trace(scenario, e.a, e.b) + trace(scenario, e.b, e.a)
            for e in scenario.map.edges.values() if not e.closed}


def scheme_gaps(scenario, points):
    """Closest approach for every pair of places two robots may be at the same time under the
    safe scheme: a robot holds the node it stands on, and both end nodes of the edge it drives."""
    spec = scenario.map
    nodes = {n.id: [(n.x, n.y)] for n in spec.nodes.values()}
    edges = [e for e in spec.edges.values() if e.id in points]
    out = []
    ids = sorted(nodes)
    for i, n1 in enumerate(ids):
        for n2 in ids[i + 1:]:
            out.append((f'{n1} / {n2}', gap(nodes[n1], nodes[n2])))
    for e in edges:
        for n in ids:
            if n not in (e.a, e.b):
                out.append((f'{e.id} / {n}', gap(points[e.id], nodes[n])))
    for i, e1 in enumerate(edges):
        for e2 in edges[i + 1:]:
            if not {e1.a, e1.b} & {e2.a, e2.b}:
                out.append((f'{e1.id} / {e2.id}', gap(points[e1.id], points[e2.id])))
    return out


@pytest.mark.parametrize('name', ['single.yaml', 'fleet.yaml'])
def test_safe_scheme_never_collides_on_nominal_maps(name):
    scenario = load_scenario(os.path.join(SCENARIOS, name))
    limit = scenario.robot_model.collision_distance
    gaps = scheme_gaps(scenario, edge_points(scenario))
    worst = min(gaps, key=lambda g: g[1])
    assert worst[1] >= limit, worst


# A narrow fork: N-X and N-Y leave N about 17 degrees apart. The checker accepts it.
FORK = {
    'format_version': 1, 'name': 'fork', 'seed': 1, 'duration_s': 60,
    'map': {
        'bounds': {'x': [-1.2, 2.5], 'y': [-0.5, 1.5]},
        'nodes': [
            {'id': 'N', 'kind': 'home', 'x': 0.0, 'y': 0.0},
            {'id': 'H2', 'kind': 'home', 'x': -0.8, 'y': 0.0},
            {'id': 'X', 'kind': 'pickup', 'x': 2.0, 'y': 0.0},
            {'id': 'Y', 'kind': 'dropoff', 'x': 2.0, 'y': 0.6},
            {'id': 'C', 'kind': 'charger', 'x': -0.8, 'y': 1.0},
        ],
        'edges': [
            {'a': 'N', 'b': 'X'}, {'a': 'N', 'b': 'Y'},
            {'a': 'H2', 'b': 'N', 'single_lane': True}, {'a': 'H2', 'b': 'C', 'single_lane': True},
        ],
    },
    'robots': [{'name': 'robot_1', 'home': 'N'}, {'name': 'robot_2', 'home': 'H2'}],
}


def test_narrow_fork_is_safe_only_if_robots_hold_both_end_nodes():
    scenario = parse_scenario(copy.deepcopy(FORK))   # the checker accepts the map
    limit = scenario.robot_model.collision_distance
    points = edge_points(scenario)
    worst = min(scheme_gaps(scenario, points), key=lambda g: g[1])
    assert worst[1] >= limit, worst
    # Two robots on N-X and N-Y at once, both already clear of N (farther than collision_distance
    # from it), still touch. So "one robot per node" is not enough if a robot gives up a node as
    # soon as it leaves: the scheme has to make it hold both end nodes of the edge it drives.
    n = scenario.map.nodes['N']

    def clear_of_n(ps):
        return [p for p in ps if math.dist(p, (n.x, n.y)) > limit]

    assert gap(clear_of_n(points['N-X']), clear_of_n(points['N-Y'])) < limit
