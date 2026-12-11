# Published by amr_node on /robot_state twice a second.

string STATUS_IDLE="IDLE"
string STATUS_MOVING="MOVING"
string STATUS_CHARGING="CHARGING"

string robot_id
float64 x             # metres
float64 y             # metres
float32 battery       # percent, 0-100
string status         # one of the STATUS_* constants above
string current_goal   # shelf the robot is heading to, empty when idle
