# Lane perception output published by lane_node (Subteam B)
# Robot-centric ROS REP-103 sign convention (+X forward, +Y left, +Z up):
#   e_y   > 0 : active lane center is to the LEFT of the robot  (+angular.z turns left)
#   e_psi > 0 : active lane direction points LEFT of robot      (+angular.z turns left)
std_msgs/Header header
float32 e_y          # Lateral offset of active lane center in robot frame [m] (+ = left)
float32 e_psi        # Heading angle of active lane relative to robot heading [rad] (+ = left)
float32 confidence   # Detection confidence in [0.0, 1.0]
