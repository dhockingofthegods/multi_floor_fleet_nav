std_msgs/Header header
uint8 NOMINAL=0
uint8 DEGRADED=1
uint8 CRITICAL_LOST=2
uint8 state
float32 confidence_score        # Smoothed intrinsic confidence q_bar [0..1]
string fault_code               # "NONE", "WHEEL_SLIP", "LIDAR_OCCLUSION", "POSE_JUMP", "DEGENERATE"
bool estop_active
string last_blackbox_path       # Path to latest dumped .mcap incident file
