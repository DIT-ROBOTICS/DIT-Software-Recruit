"""Unit tests for Graph. Run: colcon test --packages-select fleet_coordinator && colcon test-result --verbose
(or plain `python3 -m pytest src/fleet_coordinator/test` after sourcing install/)."""
from types import SimpleNamespace as NS

from fleet_coordinator.graph import Graph


def make_graph(nodes, edges):
    """nodes: {id: (x, y)}; edges: [(a, b)] or [(a, b, {'closed': True, 'single_lane': True})]."""
    msg = NS(version=1, robots=['robot_1'],
             nodes=[NS(id=i, kind='waypoint', x=x, y=y) for i, (x, y) in nodes.items()],
             edges=[])
    for e in edges:
        opts = e[2] if len(e) > 2 else {}
        msg.edges.append(NS(id=f'{e[0]}-{e[1]}', node_a=e[0], node_b=e[1],
                            single_lane=opts.get('single_lane', False),
                            closed=opts.get('closed', False)))
    return Graph.from_msg(msg)


# A square A-B-C-D with a long diagonal A-C.
#   D ---- C
#   |    / |
#   A ---- B
SQUARE = {'A': (0, 0), 'B': (1, 0), 'C': (1, 1), 'D': (0, 1)}


def test_same_node():
    g = make_graph(SQUARE, [('A', 'B')])
    assert g.shortest_path('A', 'A') == ['A']


def test_prefers_shorter_distance_not_fewer_hops():
    # A-C direct is 5 m, A-B-C is 2 m.
    nodes = {'A': (0, 0), 'B': (1, 0), 'C': (1, 1), 'Far': (0, 5)}
    g = make_graph(nodes, [('A', 'B'), ('B', 'C'), ('A', 'Far'), ('Far', 'C')])
    assert g.shortest_path('A', 'C') == ['A', 'B', 'C']


def test_edges_are_bidirectional():
    g = make_graph(SQUARE, [('A', 'B'), ('B', 'C')])
    assert g.shortest_path('C', 'A') == ['C', 'B', 'A']


def test_closed_edge_is_avoided():
    g = make_graph(SQUARE, [('A', 'B', {'closed': True}), ('B', 'C'), ('C', 'D'), ('D', 'A')])
    assert g.shortest_path('A', 'B') == ['A', 'D', 'C', 'B']


def test_blocked_node_is_routed_around():
    g = make_graph(SQUARE, [('A', 'B'), ('B', 'C'), ('C', 'D'), ('D', 'A')])
    assert g.shortest_path('A', 'C', blocked={'B'}) == ['A', 'D', 'C']
    assert g.shortest_path('A', 'C', blocked={'B', 'D'}) is None
    assert g.shortest_path('A', 'B', blocked={'B'}) is None   # goal itself held
    assert g.shortest_path('A', 'A', blocked={'A'}) == ['A']  # start is always allowed


def test_unreachable_returns_none():
    g = make_graph(SQUARE, [('A', 'B'), ('C', 'D')])
    assert g.shortest_path('A', 'C') is None
