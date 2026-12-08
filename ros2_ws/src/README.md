# ROS 2 Jazzy Workspace (Streamlined 3-Package Layout)

Scaffolded placeholder packages (compiling stubs ready for subteam implementation):
- `amr_interfaces` (`ament_cmake`, Laptop + Pi 4): `LaneState.msg`, `ObstacleState.msg`
- `amr_robot` (`ament_python`, Laptop + Pi 4): `lane_node.py` (unified OpenCV + ROS 2), `obstacle_node.py`, `control_node.py`, `esp32_bridge_node.py`, pure ROS 2 `urdf/amr.urdf.xacro`, `config/` YAMLs (`lane_vision.yaml`, `safe_mode.yaml`, `fast_mode.yaml`, `camera_calib.yaml`, `ekf.yaml`), `launch/core.launch.py` & `real.launch.py`
- `amr_sim` (`ament_python`, Laptop Only — add `COLCON_IGNORE` on Pi 4): Gazebo Harmonic Task 1 & 2 worlds, `urdf/amr_gz.urdf.xacro`, `config/gz_bridge.yaml`, `launch/sim.launch.py`

## Workspace Build Rules
- Clone into a path with **no spaces** (e.g., `~/MCT443s-AMR-Project`).
- Run `colcon build --symlink-install` in a **clean terminal** (only `/opt/ros/jazzy/setup.bash` sourced).
- Source `install/setup.bash` (`ws_amr`) in every terminal running AMR nodes or custom messages.
- On RPi 4: `touch ros2_ws/src/amr_sim/COLCON_IGNORE` before building.
