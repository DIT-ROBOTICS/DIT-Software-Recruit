"""Sim time stamps (needs the ROS 2 Python message packages)."""
from fleet_sim.sim_node import to_time


def test_no_jump_back_at_second_boundaries():
    t, last = 0.0, -1
    for _ in range(5000):  # 100 s of 0.02 s steps, accumulating float error
        t += 0.02
        stamp = to_time(t)
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        assert ns > last
        assert stamp.nanosec < 1_000_000_000
        last = ns


def test_rounds_to_the_nearest_nanosecond():
    stamp = to_time(1.9999999999)
    assert (stamp.sec, stamp.nanosec) == (2, 0)
