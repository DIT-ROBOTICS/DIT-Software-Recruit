# Published on /<robot>/status at 5 Hz. Stops publishing if the robot fails.
std_msgs/Header header
string robot
string at_node        # node id when stopped at a node, empty while driving
string carrying_job   # job id, empty when not carrying
float32 battery       # 0.0 .. 1.0
