"""Coordinator state on disk, so a SIGKILLed coordinator's successor can pick up the plan.

No ROS here (unit-testable). The file is a single JSON document, replaced atomically
(write a temp file, rename), so a kill mid-write leaves the previous version intact. No fsync:
a SIGKILLed process loses nothing the kernel already has (page cache); only a power cut would,
and that is not a failure we handle. The coordinator writes this file every tick while robots
move, so fsync would cost real time for no benefit.

Which file: one per launch, named by FLEET_RUN_ID, which exam_launch.py generates once per
`ros2 launch` and passes to every (re)spawn of the coordinator. A file from an earlier run
therefore has a different name and is never read. (Locally, /tmp keeps files from earlier
runs; in evaluation each run is a fresh container, but we don't rely on that.)
"""
import json
import os
import tempfile

VERSION = 1


def state_path(state_dir, run_id):
    safe = ''.join(c for c in run_id if c.isalnum() or c in '-_') or 'manual'
    return os.path.join(state_dir, f'coordinator-{safe}.json')


def save(path, state):
    """Atomically replace `path` with `state` (a JSON-able dict). Returns the JSON text."""
    text = json.dumps({'version': VERSION, **state}, sort_keys=True)
    directory = os.path.dirname(path) or '.'
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=directory, prefix='.coordinator-', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w') as f:
            f.write(text)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return text


def load(path):
    """The saved state dict, or None if there is none (or it is unreadable/incompatible)."""
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict) or data.get('version') != VERSION:
        return None
    return data


def job_to_dict(job):
    return {'id': job.id, 'pickup': job.pickup, 'dropoff': job.dropoff,
            'priority': int(job.priority),
            'deadline': [int(job.deadline.sec), int(job.deadline.nanosec)]}


def job_from_dict(d, job_cls):
    job = job_cls(id=d['id'], pickup=d['pickup'], dropoff=d['dropoff'], priority=d['priority'])
    job.deadline.sec, job.deadline.nanosec = d['deadline']
    return job
