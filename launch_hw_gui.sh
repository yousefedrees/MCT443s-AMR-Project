#!/usr/bin/env bash
# One-click launcher for the MCT443s AMR Hardware Calibration & Control Studio GUI
# Runs on your laptop over Wi-Fi (controlling headless Raspberry Pi 4 via SSH + ROS 2 DDS)
# or directly via USB to the ESP32.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "${SCRIPT_DIR}/ros2_ws/install/setup.bash"

exec ros2 run amr_robot hw_gui "$@"
