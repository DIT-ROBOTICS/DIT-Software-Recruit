import copy
import os

import pytest

from fleet_sim.scenario import ScenarioError, load_scenario, parse_scenario

SCENARIOS = os.path.join(os.path.dirname(__file__), '..', 'scenarios')

# Smallest valid scenario: a straight line H1 - W1 - P1 - D1 - CH.
BASE = {
    'format_version': 1,
    'name': 'tiny',
    'seed': 1,
    'duration_s': 100,
    'map': {
        'bounds': {'x': [0, 5], 'y': [0, 2]},
        'nodes': [
            {'id': 'H1', 'kind': 'home', 'x': 0.5, 'y': 1.0},
            {'id': 'W1', 'kind': 'waypoint', 'x': 1.5, 'y': 1.0},
            {'id': 'P1', 'kind': 'pickup', 'x': 2.5, 'y': 1.0},
            {'id': 'D1', 'kind': 'dropoff', 'x': 3.5, 'y': 1.0},
            {'id': 'CH', 'kind': 'charger', 'x': 4.5, 'y': 1.0},
        ],
        'edges': [
            {'a': 'H1', 'b': 'W1'},
            {'a': 'W1', 'b': 'P1', 'single_lane': True},
            {'a': 'P1', 'b': 'D1'},
            {'a': 'D1', 'b': 'CH'},
        ],
    },
    'robots': [{'name': 'robot_1', 'home': 'H1'}],
}


def scenario(**changes):
    data = copy.deepcopy(BASE)
    data.update(changes)
    return data


def problems(data):
    with pytest.raises(ScenarioError) as info:
        parse_scenario(data)
    return info.value.problems


def test_base_is_valid():
    s = parse_scenario(scenario())
    assert s.map.edges['W1-P1'].single_lane
    assert not s.map.edges['H1-W1'].single_lane
    assert s.robots[0].battery == 1.0
    assert s.jobs == () and s.events == ()


@pytest.mark.parametrize('name', ['single.yaml', 'fleet.yaml'])
def test_nominal_scenarios_load(name):
    s = load_scenario(os.path.join(SCENARIOS, name))
    assert s.map.nodes_of_kind('charger') == ['CH']
    assert s.jobs, 'nominal scenarios must have jobs'
    assert [j.at_s for j in s.jobs] == sorted(j.at_s for j in s.jobs)


def test_single_scenario_contents():
    s = load_scenario(os.path.join(SCENARIOS, 'single.yaml'))
    assert [r.name for r in s.robots] == ['robot_1']
    assert [j.id for j in s.jobs] == ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
    j3 = s.jobs[2]
    assert j3.priority == 'urgent' and j3.deadline_s == j3.at_s + 300.0


def test_generator_is_deterministic_and_bounded():
    gen = {'generator': {'mean_interval_s': 5, 'start_s': 10, 'until_s': 80,
                         'urgent_prob': 0.5, 'deadline_s': 30}}
    a = parse_scenario(scenario(jobs=gen))
    b = parse_scenario(scenario(jobs=gen))
    c = parse_scenario(scenario(jobs=gen, seed=2))
    assert a.jobs == b.jobs
    assert a.jobs != c.jobs
    assert all(10 < j.at_s <= 80 for j in a.jobs)
    assert all(j.deadline_s == pytest.approx(j.at_s + 30) for j in a.jobs)
    assert len({j.id for j in a.jobs}) == len(a.jobs)
    assert {j.pickup for j in a.jobs} == {'P1'} and {j.dropoff for j in a.jobs} == {'D1'}


def test_explicit_and_generated_jobs_merge_sorted():
    jobs = {'list': [{'id': 'J1', 'at_s': 50, 'pickup': 'P1', 'dropoff': 'D1'}],
            'generator': {'mean_interval_s': 10}}
    s = parse_scenario(scenario(jobs=jobs))
    assert 'J1' in [j.id for j in s.jobs]
    assert [j.at_s for j in s.jobs] == sorted(j.at_s for j in s.jobs)


def test_rng_streams_are_reproducible_and_independent():
    s = parse_scenario(scenario())
    assert s.rng('cargo').random() == s.rng('cargo').random()
    assert s.rng('cargo').random() != s.rng('faults').random()


def test_reports_every_problem_at_once():
    data = scenario(format_version=2, robots=[{'name': 'Robot 1', 'home': 'W1'}])
    data['map']['nodes'][0]['colour'] = 'red'
    found = problems(data)
    assert any('format_version' in p for p in found)
    assert any('unknown key "colour"' in p and 'map.nodes[0]' in p for p in found)
    assert any('must match' in p for p in found)
    assert any('not a home node' in p for p in found)


def test_unknown_top_level_key():
    assert any('unknown key "robot"' in p for p in problems(scenario(robot=[])))


def test_nodes_too_close():
    data = scenario()
    data['map']['nodes'][1]['x'] = 0.9  # 0.4 m from H1
    assert any('"H1" and "W1"' in p for p in problems(data))


def test_node_too_close_to_edge():
    data = scenario()
    data['map']['nodes'].append({'id': 'X', 'kind': 'waypoint', 'x': 3.0, 'y': 1.3})
    data['map']['edges'].append({'a': 'X', 'b': 'D1'})
    found = problems(data)
    assert any('node "X"' in p and 'edge "P1-D1"' in p for p in found)


def test_crossing_edges():
    data = scenario()
    data['map']['nodes'] += [{'id': 'A', 'kind': 'waypoint', 'x': 3.0, 'y': 0.2},
                             {'id': 'B', 'kind': 'waypoint', 'x': 3.0, 'y': 1.8}]
    data['map']['edges'] += [{'a': 'A', 'b': 'B'}, {'a': 'A', 'b': 'D1'}]
    assert any('edges "P1-D1" and "A-B"' in p for p in problems(data))


def test_disconnected_by_closed_edge():
    data = scenario()
    data['map']['edges'][3]['closed'] = True
    assert any('not connected' in p and 'CH' in p for p in problems(data))


def test_node_outside_bounds():
    data = scenario()
    data['map']['nodes'][4]['x'] = 4.95
    assert any('outside map.bounds' in p for p in problems(data))


def test_bad_edges():
    data = scenario()
    data['map']['edges'] += [{'a': 'P1', 'b': 'W1'}, {'a': 'D1', 'b': 'NOPE'},
                             {'a': 'CH', 'b': 'CH'}]
    found = problems(data)
    assert any('duplicate edge between' in p for p in found)
    assert any('unknown node "NOPE"' in p for p in found)
    assert any('to itself' in p for p in found)


def test_robots_need_distinct_homes():
    data = scenario(robots=[{'name': 'robot_1', 'home': 'H1'},
                            {'name': 'robot_2', 'home': 'H1'}])
    assert any('shared with another robot' in p for p in problems(data))


def test_needs_a_charger():
    data = scenario()
    data['map']['nodes'][4]['kind'] = 'dropoff'
    assert any('charger' in p for p in problems(data))


def test_job_nodes_must_have_right_kind():
    jobs = {'list': [{'id': 'J1', 'at_s': 0, 'pickup': 'D1', 'dropoff': 'P1'}]}
    found = problems(scenario(jobs=jobs))
    assert any('pickup "D1" is a dropoff node' in p for p in found)
    assert any('dropoff "P1" is a pickup node' in p for p in found)


def test_job_after_end_of_run():
    jobs = {'list': [{'id': 'J1', 'at_s': 500, 'pickup': 'P1', 'dropoff': 'D1'}]}
    assert any('at_s' in p for p in problems(scenario(jobs=jobs)))


def test_events():
    events = [{'at_s': 30, 'type': 'robot_fault', 'robot': 'any', 'where': 'single_lane_edge'},
              {'at_s': 10, 'type': 'close_edge', 'edge': 'P1-D1'}]
    s = parse_scenario(scenario(events=events))
    assert [e.type for e in s.events] == ['close_edge', 'robot_fault']
    assert s.events[1].where == 'single_lane_edge'


def test_bad_events():
    events = [{'at_s': 10, 'type': 'close_edge', 'edge': 'X-Y'},
              {'at_s': 10, 'type': 'robot_fault', 'robot': 'robot_9'},
              {'at_s': 10, 'type': 'robot_fault', 'robot': 'robot_1', 'where': 'roof'},
              {'at_s': 10, 'type': 'explode'}]
    found = problems(scenario(events=events))
    assert any('unknown edge "X-Y"' in p for p in found)
    assert any('unknown robot "robot_9"' in p for p in found)
    assert any('events[2].where' in p for p in found)
    assert any('events[3].type' in p for p in found)


def test_cargo_and_model_overrides():
    s = parse_scenario(scenario(cargo={'load': {'min_s': 4, 'max_s': 9, 'fail_prob': 0.2}},
                                robot_model={'max_speed': 0.3}))
    assert (s.load.min_s, s.load.max_s, s.load.fail_prob) == (4, 9, 0.2)
    assert s.unload.min_s == 1.5
    assert s.robot_model.max_speed == 0.3


def test_cargo_range_order():
    found = problems(scenario(cargo={'unload': {'min_s': 5, 'max_s': 1}}))
    assert any('max_s must be >= min_s' in p for p in found)


def test_harness_section_is_passed_through():
    s = parse_scenario(scenario(harness={'anything': [1, 2]}))
    assert s.harness == {'anything': [1, 2]}
