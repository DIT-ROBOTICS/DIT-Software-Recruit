# Published on /fleet/events for evidence and grading. Do not use it for control.
uint8 COLLISION=0
uint8 DELIVERED=1
uint8 ROBOT_FAULT=2
uint8 BATTERY_EMPTY=3

builtin_interfaces/Time stamp
uint8 kind
string[] robots
string detail
