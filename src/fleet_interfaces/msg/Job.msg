# Published on /jobs (reliable, transient local, depth 100).
uint8 PRIORITY_NORMAL=0
uint8 PRIORITY_URGENT=1

string id
string pickup      # node id of kind "pickup"
string dropoff     # node id of kind "dropoff"
uint8 priority
builtin_interfaces/Time deadline
