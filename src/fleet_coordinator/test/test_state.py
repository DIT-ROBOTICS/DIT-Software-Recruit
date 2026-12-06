import json
import os

from fleet_coordinator import state


def test_roundtrip_and_atomic_replace(tmp_path):
    p = state.state_path(str(tmp_path), 'abc123')
    assert state.load(p) is None                      # nothing saved yet
    state.save(p, {'boots': 1, 'robots': {'robot_1': {'job': 'J1'}}})
    state.save(p, {'boots': 2, 'robots': {}})
    data = state.load(p)
    assert data['boots'] == 2 and data['robots'] == {}
    assert not [f for f in os.listdir(tmp_path) if f.endswith('.tmp')]  # no temp files left


def test_run_id_isolates_runs(tmp_path):
    a = state.state_path(str(tmp_path), 'run-a')
    b = state.state_path(str(tmp_path), 'run-b')
    state.save(a, {'boots': 7})
    assert a != b and state.load(b) is None           # a new launch never reads an old file


def test_unreadable_or_foreign_file_is_ignored(tmp_path):
    p = state.state_path(str(tmp_path), 'x')
    with open(p, 'w') as f:
        f.write('{ truncated')
    assert state.load(p) is None
    with open(p, 'w') as f:
        json.dump({'version': 999}, f)
    assert state.load(p) is None


def test_run_id_is_sanitized(tmp_path):
    p = state.state_path(str(tmp_path), '../../etc/passwd')
    assert os.path.dirname(p) == str(tmp_path)
