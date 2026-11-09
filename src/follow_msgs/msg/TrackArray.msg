# All people currently tracked by the camera

std_msgs/Header header
Track[] tracks
int32 target_id             # id of the locked target track, -1 if none
string status               # why the selector is (not) locked
