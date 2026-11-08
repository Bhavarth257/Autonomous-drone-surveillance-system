# Mission manager state, published at 10 Hz

uint8 IDLE=0
uint8 TAKEOFF=1
uint8 TRANSIT=2
uint8 DESCEND=3
uint8 FOLLOW=4
uint8 ORBIT=5
uint8 LOST=6
uint8 SEARCH=7
uint8 RETURN=8
uint8 LANDING=9

std_msgs/Header header

uint8 state
string state_name

# Target as seen by the mission manager (NED, PX4 local frame)
bool target_valid
float32 target_age_s
float32 target_distance_m      # horizontal, vehicle to target
float32 target_speed_mps
float32[3] target_position

# Active reference sent to control_node (NED)
float32[3] setpoint_position
float32 setpoint_yaw

# Human-readable reason for the last transition
string message
