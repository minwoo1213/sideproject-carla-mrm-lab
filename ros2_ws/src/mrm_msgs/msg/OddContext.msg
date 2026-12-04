std_msgs/Header header
bool in_junction
float32 dist_to_junction_m    # metres to next junction ahead; -1 = none in lookahead
uint8 LANE_DRIVING=0
uint8 LANE_SHOULDER=1
uint8 LANE_SIDEWALK=2
uint8 LANE_OTHER=3
uint8 lane_type
float32 speed_limit_mps
float32 dist_to_safe_stop_m   # metres to next safe-stop candidate; -1 = none
bool shoulder_available
float32 lane_width_m
float32 lane_offset_m
