# One person tracked by the camera, on the ground plane (NED, PX4 local)

int32 id
float32[2] position         # north, east (m)
float32[2] velocity         # north, east (m/s)
float32 confidence          # last detector confidence
float32 gps_score           # match against the target GPS: lower is better, -1 = not scored yet
float32[4] bbox             # last image box: x_center, y_center, width, height (px)
bool is_target
