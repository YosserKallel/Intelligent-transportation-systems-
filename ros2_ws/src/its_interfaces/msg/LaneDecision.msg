std_msgs/Header header
int32 target_lane      # Desired lane index (0 .. num_lanes-1)
int8 action            # -1 = shift right, 0 = keep lane, +1 = shift left
float64 target_speed   # Desired cruising speed (m/s)
string reason          # Human-readable explanation for logging/debugging
