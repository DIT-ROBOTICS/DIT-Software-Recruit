# Scenario format

A scenario file describes one run: the map, the robots, how cargo handling behaves, which jobs
arrive, and what changes during the run. `world_launch.py scenario:=<file>` loads it.

| File | Use |
|---|---|
| `single.yaml` | Task 1: one robot, six fixed jobs |
| `fleet.yaml` | Task 2: three robots, generated jobs |

**Write your own.** Copy a file, change it, and check it:

```bash
ros2 run fleet_sim check_scenario my_scenario.yaml          # validate + summary
ros2 run fleet_sim check_scenario my_scenario.yaml --jobs   # also list every job
ros2 launch fleet_sim world_launch.py scenario:=$PWD/my_scenario.yaml
```

The checker reports every problem at once. Unknown keys are errors, so a typo never silently
does nothing.

## Reference

Times are seconds of **sim time** from the start of the run. Distances are meters in frame
`map`. Keys marked *optional* show their default.

```yaml
format_version: 1          # always 1
name: fleet
seed: 2026                 # drives every random choice (jobs, cargo timing, failures)
duration_s: 600            # length of the run

map:
  bounds: {x: [0.0, 6.0], y: [0.0, 4.0]}
  nodes:
    - {id: L1, kind: waypoint, x: 1.0, y: 1.0}   # kind: waypoint | pickup | dropoff | charger | home
  edges:
    - {a: L1, b: L2}                             # id defaults to "L1-L2"
    - {a: L4, b: DR, single_lane: true}          # optional: single_lane false, closed false
    - {id: gate, a: DR, b: R3, closed: true}     # optional explicit id

robots:
  - {name: robot_1, home: H1, battery: 1.0}      # optional: battery 1.0 (0.0 .. 1.0)

robot_model:               # optional, defaults shown
  radius: 0.15
  collision_distance: 0.30 # robot centers closer than this = collision
  max_speed: 0.5
  max_accel: 0.5
  max_yaw_rate: 2.0
  lane_offset: 0.2         # how far right of the centerline robots drive on two-lane edges
  battery_per_meter: 0.01
  charge_per_second: 0.02

cargo:                     # optional, defaults shown; each call takes uniform(min_s, max_s)
  load:   {min_s: 1.5, max_s: 2.5, fail_prob: 0.0}
  unload: {min_s: 1.5, max_s: 2.5, fail_prob: 0.0}

jobs:                      # optional; list and generator can be combined
  list:
    - {id: J1, at_s: 0.0, pickup: P1, dropoff: D2}
    - {id: J3, at_s: 10.0, pickup: P3, dropoff: D1, priority: urgent, deadline_s: 60}
      # optional: priority normal | urgent, deadline_s 300 (relative to at_s)
  generator:               # random arrivals, expanded once from the seed (ids G001, G002, ...)
    mean_interval_s: 12.0
    urgent_prob: 0.15      # optional, 0.0
    deadline_s: 180.0      # optional, 300
    start_s: 0.0           # optional, 0
    until_s: 600.0         # optional, duration_s
    pickups: [P1, P2]      # optional, every pickup node
    dropoffs: [D1]         # optional, every dropoff node

events:                    # optional, things that happen during the run
  - {at_s: 120, type: close_edge, edge: L4-DR}
  - {at_s: 200, type: open_edge,  edge: L4-DR}
  - {at_s: 150, type: robot_fault, robot: robot_2}
  - {at_s: 150, type: robot_fault, robot: any, where: single_lane_edge}
      # where: anywhere | node | edge | single_lane_edge (optional, anywhere).
      # The fault fires at at_s, or later, the first time the robot is there.
      # robot: any = the first robot that is there.

startup:                   # optional, defaults shown
  map_delay_s: 0.0         # /map_graph is first published this late
  job_board_delay_s: 0.0   # the job board starts this late

harness: {}                # optional; ignored by fleet_sim
```

## Map rules the checker enforces

The simulator drives each robot where your coordinator sends it; it never stops two robots from
meeting. The checker makes sure a map is fair: on every valid map, a coordinator *can* avoid
every collision. It proves this with one simple traffic scheme that never lets two robots touch:

> The coordinator reserves the node a robot stands on. Before it sends the robot along an edge,
> it also reserves the node at the far end, and it keeps both end nodes reserved until the robot
> arrives. No node is ever reserved for two robots.

Reservations here are bookkeeping inside the coordinator; the simulator knows nothing about
them. The scheme is slow, and you don't have to use it: any scheme that never collides is fine.

The rules, with the distance each one keeps between two robots that follow the scheme:

- Nodes at least `2 × collision_distance` apart: two robots standing on different nodes.
- Every edge at least `collision_distance + lane_offset` from the nodes it does not connect: a
  robot driving the edge (up to `lane_offset` off the centerline) and a robot standing on the
  node.
- Edges that share no node at least `collision_distance + 2 × lane_offset` apart, so edges never
  cross: two robots on two edges, each up to `lane_offset` off its centerline.
- Edges that share a node are not checked against each other: under the scheme, two robots are
  never on them at the same time. Without it they can touch even when both are clear of the
  node, for example where two edges leave a node at a narrow angle.
- Every node inside `bounds` by at least `radius`.
- The map connected over open edges, with at least one `charger`.
- Each robot on its own `home` node.

`test/test_map_guarantee.py` checks this with the real driver on the nominal maps.
