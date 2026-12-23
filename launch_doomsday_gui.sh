#!/usr/bin/env bash
# Launch the standalone MCT443s AMR — Avengers: Doomsday 3D Command Center GUI.
# Leaves the original launch_run_gui.sh / run_gui.py completely untouched.
#
# Usage:
#   ./launch_doomsday_gui.sh            # Live robot mode (SSH to Raspberry Pi)
#   ./launch_doomsday_gui.sh --demo     # Offline 4WD Doomsday simulator mode
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
exec python3 -m doomsday_gui.doomsday_server "$@"
