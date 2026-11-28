# ROS 2 Jazzy Workspace (Streamlined 3-Package Layout)

Planned packages (no code added yet):
- `amr_interfaces` (`ament_cmake`, Laptop + Pi 4): `LaneState.msg`, `ObstacleState.msg`
- `amr_robot` (`ament_python`, Laptop + Pi 4): `lane_vision_core.py`, `lane_node.py`, `obstacle_node.py`, `control_node.py`, `esp32_bridge_node.py`, pure ROS 2 `urdf/amr.urdf.xacro`, `config/` YAMLs, `launch/core.launch.py` & `real.launch.py`
- `amr_sim` (`ament_python`, Laptop Only — add `COLCON_IGNORE` on Pi 4): Gazebo Harmonic Task 1 & 2 worlds, `urdf/amr_gz.urdf.xacro`, `config/gz_bridge.yaml`, `launch/sim.launch.py`
