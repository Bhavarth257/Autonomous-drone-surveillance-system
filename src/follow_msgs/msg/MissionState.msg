# Mission manager state, published at 10 Hz

uint8 IDLE=0
uint8 TAKEOFF=1
uint8 TRANSIT=2
uint8 ACQUIRE=3
uint8 FOLLOW=4
uint8 ORBIT=5
uint8 LOST=6
uint8 SEARCH=7
uint8 RETURN=8
uint8 LANDING=9
uint8 MANUAL=10     # flying operator commands (/mission/manual), not following

std_msgs/Header header

uint8 state
string state_name

# Target as seen by the mission manager (NED, PX4 local frame)
bool target_valid
bool target_visual             # confirmed by the camera, not GPS alone
float32 target_age_s
float32 target_distance_m      # horizontal, vehicle to target
float32 target_speed_mps
float32[3] target_position

# Active reference sent to control_node (NED)
float32[3] setpoint_position
float32 setpoint_yaw

# Planned path (NED) currently being flown; empty when flying direct
uint16 path_points
float32 path_remaining_m

# Operator controls and live settings
bool paused                    # holding position on operator request (/mission/hold)
float32 follow_distance_m      # current follow_distance_m parameter
float32 follow_alt_m           # current follow_alt_m parameter

# Health
bool depth_ok                  # depth frames are being placed in the map (always true with depth off)
float32[2] home_position       # north, east of the pad (NED)

# Human-readable reason for the last transition
string message
