# Lane perception output published by lane_node (Subteam B: M2 + M5)
std_msgs/Header header
float32 e_y          # Lateral offset from active lane center [m]
float32 e_psi        # Heading error relative to lane tangent [rad]
float32 confidence   # Detection confidence in [0.0, 1.0]
