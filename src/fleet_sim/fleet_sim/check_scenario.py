"""Validate scenario files and print a summary.

    ros2 run fleet_sim check_scenario <scenario.yaml> [...] [--jobs]
"""
import argparse
import collections
import sys

from fleet_sim.scenario import ScenarioError, load_scenario


def summarize(s, show_jobs=False) -> str:
    kinds = collections.Counter(n.kind for n in s.map.nodes.values())
    edges = s.map.edges.values()
    single = sum(e.single_lane for e in edges)
    closed = sum(e.closed for e in edges)
    urgent = sum(j.priority == 'urgent' for j in s.jobs)
    lines = [
        f'{s.name}  (seed {s.seed}, {s.duration_s:.0f} s)',
        f'  nodes   {len(s.map.nodes)}: ' + ', '.join(f'{k} {v}' for k, v in sorted(kinds.items())),
        f'  edges   {len(s.map.edges)}: {single} single-lane, {closed} closed',
        f'  robots  {len(s.robots)}: ' + ', '.join(
            f'{r.name}@{r.home} ({r.battery:.0%})' for r in s.robots),
        f'  cargo   load {s.load.min_s}-{s.load.max_s} s fail {s.load.fail_prob:.0%}, '
        f'unload {s.unload.min_s}-{s.unload.max_s} s fail {s.unload.fail_prob:.0%}',
        f'  jobs    {len(s.jobs)} ({urgent} urgent)',
        f'  events  {len(s.events)}',
    ]
    for ev in s.events:
        target = ev.edge or f'{ev.robot} ({ev.where})'
        lines.append(f'          t={ev.at_s:7.1f}  {ev.type} {target}')
    if show_jobs:
        for j in s.jobs:
            lines.append(f'          t={j.at_s:7.1f}  {j.id} {j.pickup}->{j.dropoff} '
                         f'{j.priority} (deadline {j.deadline_s:.1f})')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('files', nargs='+')
    parser.add_argument('--jobs', action='store_true', help='list every job')
    args = parser.parse_args(argv)

    ok = True
    for path in args.files:
        try:
            print(summarize(load_scenario(path), args.jobs))
        except (ScenarioError, OSError) as exc:
            ok = False
            print(f'INVALID {exc}', file=sys.stderr)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
