# Estimated target state, NED frame (local PX4 origin)

# Where this estimate came from
uint8 SOURCE_NONE=0
uint8 SOURCE_GPS=1      # phone GPS only: no visual confirmation
uint8 SOURCE_VISUAL=2   # camera track locked onto the target
uint8 SOURCE_TRUTH=3    # simulator ground truth (testing)

std_msgs/Header header

# Position (m)
float32[3] position

# Velocity (m/s)
float32[3] velocity

# Acceleration (m/s^2)
float32[3] acceleration

uint8 source
int32 track_id          # visual track id, -1 when source is not VISUAL
