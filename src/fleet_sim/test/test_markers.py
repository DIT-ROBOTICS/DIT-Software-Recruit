"""Builds every marker for real world states (needs the ROS 2 Python message packages)."""
import os

from fleet_sim import markers
from fleet_sim.scenario import load_scenario
from fleet_sim.world import World
from builtin_interfaces.msg import Time

FLEET = os.path.join(os.path.dirname(__file__), '..', 'scenarios', 'fleet.yaml')


def test_map_markers_cover_every_edge_and_node():
    w = World(load_scenario(FLEET))
    w.closed.add('L4-DR')
    out = markers.map_markers(w, Time())
    lines = sum(len(m.points) for m in out.markers if m.ns.startswith('edges/'))
    assert lines == 2 * len(w.map.edges)
    assert sum(m.ns.startswith('nodes/') for m in out.markers) == len(w.map.nodes)
    assert any(m.ns == 'edges/closed' for m in out.markers)


def test_lane_markers_follow_the_driven_path():
    w = World(load_scenario(FLEET))
    lanes = next(m for m in markers.map_markers(w, Time()).markers if m.ns == 'lanes')
    w.start_navigation('robot_1', ['H1', 'L1', 'L2'])  # L1-L2 is two-lane
    seen = False
    for _ in range(1000):
        w.step(0.02)
        r = w.robots['robot_1']
        if r.nav and r.nav.idx == 2 and 0.1 < r.nav.s < 1.0:
            seen = True
            gap = min(_dist_to_segment(r.x, r.y, p, q)
                      for p, q in zip(lanes.points[::2], lanes.points[1::2]))
            assert gap < 1e-6
    assert seen


def _dist_to_segment(x, y, p, q):
    dx, dy = q.x - p.x, q.y - p.y
    t = max(0.0, min(1.0, ((x - p.x) * dx + (y - p.y) * dy) / (dx * dx + dy * dy)))
    return ((x - p.x - t * dx) ** 2 + (y - p.y - t * dy) ** 2) ** 0.5


def test_robot_markers_for_moving_failed_and_flat_robots():
    w = World(load_scenario(FLEET))
    w.start_navigation('robot_1', ['H1', 'L1', 'L2'])
    for _ in range(100):
        w.step(0.02)
    w.robots['robot_2'].state = 'fault'
    w.robots['robot_3'].state = 'flat'
    out = markers.robot_markers(w, Time(sec=2))
    assert len(out.markers) == 3 * len(w.robots)
    assert 'FAULT' in out.markers[5].text and 'FLAT' in out.markers[8].text
