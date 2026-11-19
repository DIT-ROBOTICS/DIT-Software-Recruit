"""RViz markers for the map and the robots."""
import math

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from fleet_sim.world import FAULT, FLAT, LANE_RAMP, World

NODE_STYLE = {  # kind: (diameter, r, g, b)
    'waypoint': (0.08, 0.75, 0.75, 0.75),
    'pickup': (0.22, 0.20, 0.55, 1.00),
    'dropoff': (0.22, 0.20, 0.80, 0.35),
    'charger': (0.24, 1.00, 0.85, 0.10),
    'home': (0.20, 0.70, 0.40, 0.90),
}
ROBOT_COLORS = [(0.95, 0.35, 0.25), (0.20, 0.70, 0.95), (0.95, 0.75, 0.15),
                (0.55, 0.85, 0.30), (0.85, 0.40, 0.85), (0.30, 0.85, 0.75)]


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def _marker(stamp, ns, mid, mtype, scale, color):
    m = Marker()
    m.header.frame_id = 'map'
    m.header.stamp = stamp
    m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
    m.color = color
    return m


def _lane_points(a, b, lane_offset):
    """Both keep-right lanes of edge a-b, as LINE_LIST segments along the path robots drive."""
    length = math.hypot(b.x - a.x, b.y - a.y)
    ux, uy = (b.x - a.x) / length, (b.y - a.y) / length
    ramp = min(LANE_RAMP, length / 2)
    out = []
    for side in (1, -1):  # right of a->b, then right of b->a
        off = side * lane_offset * ramp / LANE_RAMP
        pts = [Point(x=a.x + ux * s + uy * o, y=a.y + uy * s - ux * o, z=-0.005)
               for s, o in ((0, 0), (ramp, off), (length - ramp, off), (length, 0))]
        for p, q in zip(pts, pts[1:]):
            out += [p, q]
    return out


def map_markers(world: World, stamp) -> MarkerArray:
    out = MarkerArray()
    clear = Marker()
    clear.action = Marker.DELETEALL
    out.markers.append(clear)

    nodes = world.map.nodes
    x0, x1, y0, y1 = world.map.bounds
    border = _marker(stamp, 'bounds', 0, Marker.LINE_STRIP, (0.03, 0, 0), _color(.5, .5, .5))
    corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))
    border.points = [Point(x=float(x), y=float(y)) for x, y in corners]
    out.markers.append(border)

    styles = {'two_lane': ((0.02, 0, 0), _color(.55, .55, .55, .35)),  # centerline; lanes below
              'single_lane': ((0.07, 0, 0), _color(1.0, .55, .10)),
              'closed': ((0.04, 0, 0), _color(.8, .1, .1, .8))}
    lines = {k: _marker(stamp, f'edges/{k}', 0, Marker.LINE_LIST, *styles[k]) for k in styles}
    for e in world.map.edges.values():
        key = 'closed' if e.id in world.closed else 'single_lane' if e.single_lane else 'two_lane'
        lines[key].points += [Point(x=nodes[e.a].x, y=nodes[e.a].y, z=-0.01),
                              Point(x=nodes[e.b].x, y=nodes[e.b].y, z=-0.01)]
    out.markers += [m for m in lines.values() if m.points]
    lanes = _marker(stamp, 'lanes', 0, Marker.LINE_LIST, (0.03, 0, 0), _color(.6, .6, .6))
    for e in world.map.edges.values():
        if not e.single_lane and e.id not in world.closed:
            lanes.points += _lane_points(nodes[e.a], nodes[e.b], world.model.lane_offset)
    if lanes.points:
        out.markers.append(lanes)

    for i, n in enumerate(sorted(nodes.values(), key=lambda n: n.id)):
        size, r, g, b = NODE_STYLE[n.kind]
        dot = _marker(stamp, f'nodes/{n.kind}', i, Marker.CYLINDER, (size, size, 0.02),
                      _color(r, g, b))
        dot.pose.position.x, dot.pose.position.y = n.x, n.y
        out.markers.append(dot)
        label = _marker(stamp, 'labels', i, Marker.TEXT_VIEW_FACING, (0, 0, 0.12),
                        _color(1, 1, 1, .9))
        label.pose.position.x, label.pose.position.y, label.pose.position.z = \
            n.x, n.y + 0.17, 0.05
        label.text = n.id
        out.markers.append(label)
    return out


def robot_markers(world: World, stamp) -> MarkerArray:
    out = MarkerArray()
    radius = world.model.radius
    for i, (name, r) in enumerate(sorted(world.robots.items())):
        if r.state == FAULT:
            rgb = (0.35, 0.35, 0.35)
        elif r.state == FLAT:
            rgb = (0.15, 0.15, 0.15)
        else:
            rgb = ROBOT_COLORS[i % len(ROBOT_COLORS)]
        body = _marker(stamp, 'robots/body', i, Marker.CYLINDER,
                       (2 * radius, 2 * radius, 0.10), _color(*rgb))
        body.pose.position.x, body.pose.position.y, body.pose.position.z = r.x, r.y, 0.05
        out.markers.append(body)

        nose = _marker(stamp, 'robots/heading', i, Marker.ARROW, (0.03, 0.06, 0.06),
                       _color(1, 1, 1))
        nose.points = [Point(x=r.x, y=r.y, z=0.11),
                       Point(x=r.x + radius * math.cos(r.theta), y=r.y + radius * math.sin(r.theta),
                             z=0.11)]
        out.markers.append(nose)

        text = f'{name}\n{r.battery:.0%}'
        if r.carrying:
            text += f'\n[{r.carrying}]'
        if r.state in (FAULT, FLAT):
            text += f'\n{r.state.upper()}'
        label = _marker(stamp, 'robots/label', i, Marker.TEXT_VIEW_FACING, (0, 0, 0.11),
                        _color(*rgb))
        label.pose.position.x, label.pose.position.y, label.pose.position.z = \
            r.x, r.y - 0.32, 0.2
        label.text = text
        out.markers.append(label)
    return out
