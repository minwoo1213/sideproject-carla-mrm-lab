std_msgs/Header header
string target        # "lidar" | "comms"
uint8 NONE=0
uint8 DROP=1
uint8 DELAY=2
uint8 CORRUPT=3
uint8 action
float32 duration_sec # 0 = until cleared
float32 param        # DELAY: seconds; CORRUPT: noise magnitude
