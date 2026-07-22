std_msgs/Header header
string source        # "lidar" | "comms"
uint8 OK=0
uint8 SUSPECT=1
uint8 LOST=2
uint8 status
float32 age_sec      # seconds since last valid sample
