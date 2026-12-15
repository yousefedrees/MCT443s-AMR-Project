#!/usr/bin/env bash
# One-click launcher for the MCT443s AMR Simulation Mission Control GUI
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "${SCRIPT_DIR}/ros2_ws/install/setup.bash"

exec ros2 run amr_sim sim_gui "$@"
