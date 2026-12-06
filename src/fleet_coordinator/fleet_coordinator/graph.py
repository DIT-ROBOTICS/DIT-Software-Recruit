"""Map model built from fleet_interfaces/MapGraph. No ROS dependencies, so it is unit-testable."""
import heapq
import math
from dataclasses import dataclass, field


@dataclass
class Graph:
    version: int = 0
    pos: dict = field(default_factory=dict)        # node id -> (x, y)
    kind: dict = field(default_factory=dict)       # node id -> 'waypoint' | 'pickup' | ...
    adj: dict = field(default_factory=dict)        # node id -> {neighbor id: edge length (m)}
    single_lane: set = field(default_factory=set)  # frozenset({a, b}) for single-lane edges
    robots: list = field(default_factory=list)     # robot namespaces, e.g. 'robot_1'

    @classmethod
    def from_msg(cls, msg):
        g = cls(version=msg.version, robots=list(msg.robots))
        for n in msg.nodes:
            g.pos[n.id] = (n.x, n.y)
            g.kind[n.id] = n.kind
            g.adj[n.id] = {}
        for e in msg.edges:
            if e.single_lane:
                g.single_lane.add(frozenset((e.node_a, e.node_b)))
            if e.closed:
                continue  # closed edges cannot be driven: leave them out of adjacency
            d = math.dist(g.pos[e.node_a], g.pos[e.node_b])
            g.adj[e.node_a][e.node_b] = d
            g.adj[e.node_b][e.node_a] = d
        return g

    def path_length(self, path):
        return sum(self.adj[a][b] for a, b in zip(path, path[1:]))

    def distance(self, start, goal):
        """Driving distance over open edges, or None if unreachable."""
        path = self.shortest_path(start, goal)
        return None if path is None else self.path_length(path)

    def nodes_of_kind(self, kind):
        return [n for n, k in self.kind.items() if k == kind]

    def shortest_path(self, start, goal, blocked=frozenset()):
        """Return the list of node ids from start to goal (inclusive) over open edges,
        or None if goal is unreachable. start == goal -> [start].
        Nodes in `blocked` are never entered (start itself is always allowed).

        Dijkstra over self.adj (edge weight = length in meters). The result is sent as-is to
        the navigate action, so path[0] is `start`.
        """
        if start not in self.adj or goal not in self.adj or (goal in blocked and goal != start):
            return None
        dist = {start: 0.0}
        prev = {}
        heap = [(0.0, start)]
        while heap:
            d, node = heapq.heappop(heap)
            if node == goal:
                break
            if d > dist[node]:
                continue  # stale heap entry: a shorter route to `node` was already found
            for nb, w in self.adj[node].items():
                if nb in blocked:
                    continue
                nd = d + w
                if nd < dist.get(nb, math.inf):
                    dist[nb] = nd
                    prev[nb] = node
                    heapq.heappush(heap, (nd, nb))
        if goal not in dist:
            return None
        path = [goal]
        while path[-1] != start:
            path.append(prev[path[-1]])
        path.reverse()
        return path
