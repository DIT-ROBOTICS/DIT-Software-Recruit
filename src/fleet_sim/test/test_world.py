import copy
import math

import pytest

from fleet_sim.scenario import parse_scenario
from fleet_sim.world import CARGO, FAULT, FLAT, IDLE, World

DT = 0.02

#  H2
#    \
#  H1--A--P1==B--CH        == single-lane
#             |
#             D1
BASE = {
    'format_version': 1, 'name': 'line', 'seed': 3, 'duration_s': 300,
    'map': {
        'bounds': {'x': [0, 5], 'y': [0, 3]},
        'nodes': [
            {'id': 'H1', 'kind': 'home', 'x': 0.5, 'y': 1.0},
            {'id': 'H2', 'kind': 'home', 'x': 0.5, 'y': 2.0},
            {'id': 'A', 'kind': 'waypoint', 'x': 1.5, 'y': 1.0},
            {'id': 'P1', 'kind': 'pickup', 'x': 2.5, 'y': 1.0},
            {'id': 'B', 'kind': 'waypoint', 'x': 3.5, 'y': 1.0},
            {'id': 'D1', 'kind': 'dropoff', 'x': 3.5, 'y': 2.0},
            {'id': 'CH', 'kind': 'charger', 'x': 4.5, 'y': 1.0},
        ],
        'edges': [
            {'a': 'H1', 'b': 'A'}, {'a': 'H2', 'b': 'A'}, {'a': 'A', 'b': 'P1'},
            {'a': 'P1', 'b': 'B', 'single_lane': True},
            {'a': 'B', 'b': 'D1'}, {'a': 'B', 'b': 'CH'},
        ],
    },
    'robots': [{'name': 'robot_1', 'home': 'H1'}],
    'jobs': {'list': [{'id': 'J1', 'at_s': 0, 'pickup': 'P1', 'dropoff': 'D1'},
                      {'id': 'J2', 'at_s': 50, 'pickup': 'P1', 'dropoff': 'D1'}]},
}


def world(**changes):
    data = copy.deepcopy(BASE)
    data.update(changes)
    return World(parse_scenario(data))


def run_until(w, predicate, limit_s=60.0):
    """Step until predicate(events) is true; returns every event seen."""
    seen = []
    for _ in range(int(limit_s / DT)):
        events = w.step(DT)
        seen.extend(events)
        if predicate(events):
            return seen
    raise AssertionError(f'condition not reached within {limit_s} s; events: {seen[-5:]}')


def nav_done(events):
    return any(e[0] == 'nav_done' for e in events)


def last(events, kind):
    return [e for e in events if e[0] == kind][-1]


def drive(w, name, path):
    assert w.start_navigation(name, path) is None
    return last(run_until(w, nav_done), 'nav_done')


# -- navigation --------------------------------------------------------------------------------

def test_rejects_invalid_goals():
    w = world()
    assert 'path[0] must be' in w.check_navigation('robot_1', ['A', 'P1'])
    assert 'no edge between' in w.check_navigation('robot_1', ['H1', 'P1'])
    assert 'empty' in w.check_navigation('robot_1', [])
    w.closed.add('A-P1')
    assert 'closed' in w.check_navigation('robot_1', ['H1', 'A', 'P1'])
    w.closed.clear()
    w.start_navigation('robot_1', ['H1', 'A'])
    assert 'busy' in w.check_navigation('robot_1', ['H1', 'A'])


def test_single_node_path_succeeds_immediately():
    w = world()
    assert drive(w, 'robot_1', ['H1']) == ('nav_done', 'robot_1', 'succeeded', '', 'H1')


def test_straight_path_is_one_smooth_trapezoid():
    w = world()
    r = w.robots['robot_1']
    w.start_navigation('robot_1', ['H1', 'A', 'P1'])
    speeds = []
    run_until(w, lambda ev: (speeds.append(r.v), nav_done(ev))[1])
    # 2 m at 0.5 m/s with 0.5 m/s^2: 1 s up, 3 s cruise, 1 s down, no stop at A
    assert w.t == pytest.approx(5.0, abs=0.15)
    assert max(speeds) == pytest.approx(0.5)
    assert min(speeds[5:-5]) > 0.0, 'robot must not stop at the straight-through node A'
    for prev, cur in zip(speeds, speeds[1:-1]):
        assert abs(cur - prev) <= 0.5 * DT * 1.5 + 1e-9, 'speed must change smoothly'
    assert (r.x, r.y, r.at_node, r.state) == (2.5, 1.0, 'P1', IDLE)


def test_turns_in_place_at_corners():
    w = world()
    r = w.robots['robot_1']
    drive(w, 'robot_1', ['H1', 'A', 'P1'])
    w.start_navigation('robot_1', ['P1', 'B', 'D1'])
    turning = []

    def watch(events):
        if r.w != 0.0:
            turning.append((r.x, r.y, r.v))
        return nav_done(events)
    run_until(w, watch)
    assert turning, 'robot should rotate at B'
    assert all(p == (3.5, 1.0, 0.0) for p in turning), 'rotation happens in place at B'
    assert r.theta == pytest.approx(math.pi / 2)
    assert r.at_node == 'D1'


def test_feedback_counts_down():
    w = world()
    w.start_navigation('robot_1', ['H1', 'A', 'P1'])
    w.step(DT)
    assert w.nav_feedback('robot_1') == (1, pytest.approx(2.0, abs=0.01))
    run_until(w, lambda ev: w.robots['robot_1'].nav.idx == 2)
    idx, remaining = w.nav_feedback('robot_1')
    assert idx == 2 and remaining < 1.0


def test_cancel_finishes_the_current_edge():
    w = world()
    r = w.robots['robot_1']
    w.start_navigation('robot_1', ['H1', 'A', 'P1', 'B'])
    run_until(w, lambda ev: r.x > 1.0)
    w.request_cancel('robot_1')
    done = last(run_until(w, nav_done), 'nav_done')
    assert done == ('nav_done', 'robot_1', 'canceled', 'canceled', 'A')
    assert (r.x, r.y, r.v, r.at_node) == (1.5, 1.0, 0.0, 'A')


def test_cancel_before_moving_stops_in_place():
    w = world()
    r = w.robots['robot_1']
    drive(w, 'robot_1', ['H1', 'A', 'P1'])
    w.start_navigation('robot_1', ['P1', 'A'])  # needs a half turn first
    w.step(DT)
    w.request_cancel('robot_1')
    assert last(run_until(w, nav_done), 'nav_done')[2:] == ('canceled', 'canceled', 'P1')
    assert (r.x, r.y) == (2.5, 1.0)


def test_edge_closing_ahead_aborts_at_last_open_node():
    w = world(events=[{'at_s': 1.0, 'type': 'close_edge', 'edge': 'P1-B'}])
    w.start_navigation('robot_1', ['H1', 'A', 'P1', 'B'])
    seen = run_until(w, nav_done)
    assert ('map',) in seen and w.map_version == 2
    done = last(seen, 'nav_done')
    assert done[2] == 'aborted' and 'P1-B' in done[3] and done[4] == 'P1'


def test_keep_right_on_two_lane_edges_only():
    w = world(robots=[{'name': 'robot_1', 'home': 'H1'}, {'name': 'robot_2', 'home': 'H2'}])
    r1, r2 = w.robots['robot_1'], w.robots['robot_2']
    for r, path in ((r1, ['A', 'P1']), (r2, ['P1', 'A'])):
        r.node = path[0]
        w.start_navigation(r.name, path)
        r.nav.phase, r.nav.s = 'drive', 0.5
        w._place_on_edge(r)
    assert math.hypot(r1.x - r2.x, r1.y - r2.y) == pytest.approx(0.4)
    assert r1.y < 1.0 < r2.y  # each on its own right-hand side
    for r, path in ((r1, ['P1', 'B']), (r2, ['B', 'P1'])):
        r.nav.path, r.nav.idx = path, 1
        w._place_on_edge(r)
    assert r1.y == r2.y == 1.0  # single-lane: centerline


# -- collisions --------------------------------------------------------------------------------

def test_collision_reported_once_per_contact():
    w = world(robots=[{'name': 'robot_1', 'home': 'H1'}, {'name': 'robot_2', 'home': 'H2'}])
    r1, r2 = w.robots['robot_1'], w.robots['robot_2']
    r2.x, r2.y = r1.x + 0.1, r1.y
    first = w.step(DT) + w.step(DT)
    assert [e for e in first if e[0] == 'collision'] == [('collision', ['robot_1', 'robot_2'])]
    r2.x = r1.x + 1.0
    w.step(DT)
    r2.x = r1.x + 0.1
    assert ('collision', ['robot_1', 'robot_2']) in w.step(DT)


def test_no_collisions_at_start_of_nominal_fleet():
    from fleet_sim.scenario import load_scenario
    import os
    w = World(load_scenario(os.path.join(os.path.dirname(__file__), '..', 'scenarios',
                                         'fleet.yaml')))
    assert not [e for e in w.step(DT) if e[0] == 'collision']


# -- battery -----------------------------------------------------------------------------------

def test_battery_drains_with_distance():
    w = world()
    drive(w, 'robot_1', ['H1', 'A', 'P1'])
    assert w.robots['robot_1'].battery == pytest.approx(1.0 - 2.0 * 0.01, abs=1e-6)


def test_battery_empty_strands_robot():
    w = world(robots=[{'name': 'robot_1', 'home': 'H1', 'battery': 0.005}])
    r = w.robots['robot_1']
    w.start_navigation('robot_1', ['H1', 'A', 'P1'])
    seen = run_until(w, nav_done)
    assert ('battery_empty', 'robot_1') in seen
    assert last(seen, 'nav_done')[2:4] == ('aborted', 'battery empty')
    assert r.state == FLAT and r.at_node == '' and r.x == pytest.approx(1.0, abs=0.02)
    assert w.check_navigation('robot_1', ['H1', 'A']) == 'battery empty'


def test_charging_only_when_idle_at_charger():
    w = world(robots=[{'name': 'robot_1', 'home': 'H1', 'battery': 0.5}])
    r = w.robots['robot_1']
    run_until(w, lambda ev: w.t >= 1.0)
    assert r.battery == 0.5
    drive(w, 'robot_1', ['H1', 'A', 'P1', 'B', 'CH'])
    before, t0 = r.battery, w.t
    run_until(w, lambda ev: w.t >= t0 + 10.0)
    assert r.battery == pytest.approx(before + 10.0 * 0.02, abs=0.001)
    run_until(w, lambda ev: w.t >= t0 + 100.0, limit_s=120)
    assert r.battery == 1.0


# -- cargo -------------------------------------------------------------------------------------

def cargo_done(events):
    return any(e[0] == 'cargo_done' for e in events)


def test_load_and_unload_deliver_a_job():
    w = world()
    r = w.robots['robot_1']
    w.step(DT)  # publish J1
    assert 'not at the pickup' in w.start_cargo('robot_1', 'load', 'J1')
    drive(w, 'robot_1', ['H1', 'A', 'P1'])
    assert 'unknown job' in w.start_cargo('robot_1', 'load', 'J2')  # not published yet
    t0 = w.t
    assert w.start_cargo('robot_1', 'load', 'J1') is None
    assert r.state == CARGO and 'busy' in w.check_navigation('robot_1', ['P1', 'A'])
    done = last(run_until(w, cargo_done), 'cargo_done')
    assert done == ('cargo_done', 'robot_1', 'load', True, '', 'J1')
    assert 1.5 <= w.t - t0 <= 2.5 + DT
    assert r.carrying == 'J1' and w.loaded == {'J1': 'robot_1'}
    assert 'not at the dropoff' in w.start_cargo('robot_1', 'unload', 'J1')
    drive(w, 'robot_1', ['P1', 'B', 'D1'])
    w.start_cargo('robot_1', 'unload', 'J1')
    seen = run_until(w, cargo_done)
    assert ('delivered', 'robot_1', 'J1') in seen
    assert r.carrying == '' and w.delivered == {'J1'} and not w.loaded
    assert 'not carrying' in w.start_cargo('robot_1', 'unload', 'J1')


def test_job_cannot_be_loaded_twice():
    w = world(robots=[{'name': 'robot_1', 'home': 'H1'}, {'name': 'robot_2', 'home': 'H2'}])
    w.step(DT)
    w.robots['robot_1'].node = w.robots['robot_2'].node = 'P1'
    w.start_cargo('robot_1', 'load', 'J1')
    run_until(w, cargo_done)
    assert 'already loaded on robot_1' in w.start_cargo('robot_2', 'load', 'J1')


def test_cargo_failure_changes_nothing():
    w = world(cargo={'load': {'fail_prob': 1.0}})
    w.step(DT)
    w.robots['robot_1'].node = 'P1'
    w.start_cargo('robot_1', 'load', 'J1')
    done = last(run_until(w, cargo_done), 'cargo_done')
    assert done[3] is False and 'failed' in done[4]
    assert w.robots['robot_1'].carrying == '' and w.robots['robot_1'].state == IDLE


def test_cargo_messages_match_the_spec_table():
    # EXAM_SPEC.md §3.2 promises these exact texts; change both together or neither.
    w = world(robots=[{'name': 'robot_1', 'home': 'H1'}, {'name': 'robot_2', 'home': 'H2'}])
    w.step(DT)
    load = lambda name, job: w.start_cargo(name, 'load', job)  # noqa: E731
    unload = lambda name, job: w.start_cargo(name, 'unload', job)  # noqa: E731
    assert load('robot_1', 'J1') == 'not at the pickup node "P1"'
    assert load('robot_1', 'J2') == 'unknown job "J2"'
    w.robots['robot_1'].node = w.robots['robot_2'].node = 'P1'
    assert load('robot_1', 'J1') is None
    assert load('robot_1', 'J1') == 'robot is busy (cargo)'
    run_until(w, cargo_done)
    assert load('robot_1', 'J1') == 'already carrying job "J1"'
    assert load('robot_2', 'J1') == 'job "J1" is already loaded on robot_1'
    assert unload('robot_2', 'J1') == 'not carrying job "J1"'
    assert unload('robot_1', 'J1') == 'not at the dropoff node "D1"'
    w.robots['robot_1'].node = 'D1'
    unload('robot_1', 'J1')
    run_until(w, cargo_done)
    assert load('robot_1', 'J1') == 'job "J1" was already delivered'

    w = world(cargo={'load': {'fail_prob': 1.0}})
    w.step(DT)
    w.robots['robot_1'].node = 'P1'
    load('robot_1', 'J1')
    assert last(run_until(w, cargo_done), 'cargo_done')[4] == 'load failed, try again'


def test_cargo_timing_is_reproducible():
    def durations():
        w = world(cargo={'load': {'min_s': 1, 'max_s': 9}})
        w.step(DT)
        w.robots['robot_1'].node = 'P1'
        w.start_cargo('robot_1', 'load', 'J1')
        return w.robots['robot_1'].cargo.done_at
    assert durations() == durations()


# -- faults and startup ------------------------------------------------------------------------

def test_fault_waits_for_single_lane_edge():
    w = world(events=[{'at_s': 0.5, 'type': 'robot_fault', 'robot': 'any',
                       'where': 'single_lane_edge'}])
    r = w.robots['robot_1']
    w.start_navigation('robot_1', ['H1', 'A', 'P1', 'B'])
    seen = run_until(w, lambda ev: ('fault', 'robot_1') in ev)
    assert 2.5 < r.x < 3.5, 'fault fires on the single-lane edge P1-B'
    assert r.state == FAULT and r.at_node == ''
    x = r.x
    seen = run_until(w, lambda ev: w.t > 30)
    assert not nav_done(seen), 'a failed robot never reports'
    assert r.x == x and r.v == 0.0
    assert w.check_navigation('robot_1', ['B']) == 'robot not responding'
    assert w.start_cargo('robot_1', 'load', 'J1') == 'robot not responding'


def test_startup_delays():
    w = world(startup={'map_delay_s': 1.0, 'job_board_delay_s': 60.0})
    seen = run_until(w, lambda ev: ('map',) in ev)
    assert w.t == pytest.approx(1.0, abs=DT)
    assert not [e for e in seen if e[0] in ('board_up', 'job')]
    seen = run_until(w, lambda ev: ('board_up',) in ev, limit_s=70)
    assert w.t == pytest.approx(60.0, abs=DT)
    jobs = [e[1].id for e in seen[-3:] if e[0] == 'job']
    assert jobs == ['J1', 'J2'], 'jobs that arrived while the board was down come at once'
