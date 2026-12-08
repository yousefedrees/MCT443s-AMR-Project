# ROS 2 Jazzy Workspace

Packages currently in `ros2_ws/src/` (additional packages can be added as needed):
- `amr_interfaces` (`ament_cmake`, Laptop + Pi 4): `LaneState.msg`, `ObstacleState.msg`
- `amr_robot` (`ament_python`, Laptop + Pi 4): `lane_node.py`, `obstacle_node.py`, `control_node.py`, `esp32_bridge_node.py`, `imu_gyro_calib.py`, pure ROS 2 `urdf/amr.urdf.xacro`, `config/` YAMLs (`lane_vision.yaml`, `safe_mode.yaml`, `fast_mode.yaml`, `camera_calib.yaml`, `imu_calib.yaml`, `encoder_calib.yaml`, `tof_calib.yaml`, `ekf.yaml`), `launch/core.launch.py` & `real.launch.py`
- `amr_sim` (`ament_python`, Laptop Only — add `COLCON_IGNORE` on Pi 4): Gazebo Harmonic Task 1 & 2 worlds, `urdf/amr_gz.urdf.xacro`, `config/gz_bridge.yaml`, `launch/sim.launch.py`

## Workspace Build Rules
- Clone into a path with **no spaces** (e.g., `~/MCT443s-AMR-Project`).
- Run `colcon build --symlink-install` in a **clean terminal** (only `/opt/ros/jazzy/setup.bash` sourced).
- Source `install/setup.bash` (`ws_amr`) in every terminal running AMR nodes or custom messages.
- On RPi 4: `touch ros2_ws/src/amr_sim/COLCON_IGNORE` before building.
