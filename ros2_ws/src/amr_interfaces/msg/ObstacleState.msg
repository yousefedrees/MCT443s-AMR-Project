# Filtered obstacle detection output published by obstacle_node (Subteam B: M2)
std_msgs/Header header
bool detected        # True when filtered range meets avoidance trigger hysteresis
float32 dist_m       # Filtered obstacle distance [m]
float32 raw_m        # Latest raw range reading [m]
