# Published on /map_graph (reliable, transient local, depth 1).
# A message with a higher version replaces the previous map.
uint32 version
MapNode[] nodes
MapEdge[] edges
string[] robots    # robot namespaces, e.g. "robot_1"
