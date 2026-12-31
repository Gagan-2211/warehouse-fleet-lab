std_msgs/Header header
string state
string reason
bool owns_velocity
bool error_valid
float32 error_x           # dock pose in the robot frame
float32 error_y
float32 error_yaw
float32 cmd_v
float32 cmd_w
float32 clearance         # nearest LiDAR return from the base origin, NaN if unavailable
int32 recoveries
string target_method
string controller          # classical or learned
