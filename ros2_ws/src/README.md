# ROS 2 Jazzy Workspace

Packages in `ros2_ws/src/`:
- **`amr_interfaces`** (`ament_cmake`, Laptop + Pi 4): `LaneState.msg`, `ObstacleState.msg`.
- **`amr_robot`** (`ament_python`, Laptop + Pi 4):
  - Core autonomy nodes: `lane_node.py`, `obstacle_node.py`, `control_node.py`, `env_viz_node.py`.
  - Hardware, calibration, free-drive & GUI nodes: `esp32_bridge_node.py`, `imu_gyro_calib.py`, `tof_calib_node.py`, `encoder_filter_node.py`, `goto_pose_node.py`, `hw_gui.py` (`./launch_hw_gui.sh`), `run_gui.py` (`./launch_run_gui.sh`).
  - Pure ROS 2 4WD URDF (`urdf/amr.urdf.xacro`), YAML configs (`lane_vision.yaml`, `safe_mode.yaml`, `fast_mode.yaml`, `ekf.yaml`, `camera_calib.yaml`, `imu_calib.yaml`, `tof_calib.yaml`, `encoder_calib.yaml`, `robot_physical_parameters.yaml`), launch files (`core.launch.py`, `real.launch.py`, `display.launch.py`), and `pytest` unit tests (`test/test_core_algorithms.py`).
- **`amr_sim`** (`ament_python`, Laptop Only — add `COLCON_IGNORE` on Pi 4):
  - Gazebo Harmonic Task 1 & Task 2 worlds (`worlds/`), Gazebo URDF/physics/sensor plugins (`urdf/amr_gz.urdf.xacro`), `config/gz_bridge.yaml`, RViz2 simulation demo (`rviz/sim_demo.rviz`), PyQt5 Simulation Mission Control GUI (`amr_sim/sim_gui.py`, `./launch_sim_gui.sh`), launch files (`sim.launch.py`, `gazebo_empty.launch.py`), and `pytest` regression tests (`test/test_sim_assets.py`).

## Build & Test Commands
```bash
cd ~/MCT443s-AMR-Project/ros2_ws
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --all
```
- Clone into a path with **no spaces** (e.g., `~/MCT443s-AMR-Project`).
- On Raspberry Pi 4: `touch ros2_ws/src/amr_sim/COLCON_IGNORE` before building.
