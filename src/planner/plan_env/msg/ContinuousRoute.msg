# Shared ObjectNav path intent. Never a motor command; the environmental executor
# checks its own pose, collision envelope, watchdog and task budgets.
uint8 HOLD=0
uint8 PATH=1
uint8 SCAN=2
uint8 FACE=3
uint8 SUPERVISED_RETREAT=4
std_msgs/Header header
uint64 episode_token
uint64 route_id
uint8 mode
geometry_msgs/Point[] points
float64 heading
float64 rotation
string reason
