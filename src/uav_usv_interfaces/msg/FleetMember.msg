uint8 TYPE_UNKNOWN=0
uint8 TYPE_UAV=1
uint8 TYPE_USV=2

std_msgs/Header header
string vehicle_id
string instance_id
uint8 vehicle_type
bool online
geometry_msgs/Pose pose
geometry_msgs/Twist twist
float32 battery_percentage
string current_task