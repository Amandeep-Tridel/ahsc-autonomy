#!/usr/bin/env bash
set -euo pipefail

# Launch ArduPilot Rover/Boat SITL for standalone testing or Gazebo/VRX JSON coupling.
# Usage:
#   ./launch_ardupilot_sitl.sh                 # Standalone motorboat SITL
#   ./launch_ardupilot_sitl.sh gazebo-vrx      # Coupled to Gazebo/VRX ArduPilot plugin

MODE="${1:-motorboat}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE_PARAM="$SCRIPT_DIR/../params/ahsc_aquilon_catamaran.param"
SITL_PARAM="$SCRIPT_DIR/../params/sitl_vrx_boat.param"

if ! command -v sim_vehicle.py >/dev/null 2>&1; then
  echo "ERROR: sim_vehicle.py not found on PATH."
  echo "Install ArduPilot Rover SITL and export PATH=\$PATH:\$HOME/ardupilot/Tools/autotest"
  exit 1
fi

if [[ "$MODE" == "gazebo-vrx" ]]; then
  echo "[AHSC SITL] Starting ArduPilot Rover/Boat coupled to Gazebo/VRX JSON backend..."
  sim_vehicle.py -v Rover -f JSON \
    --add-param-file="$BASE_PARAM" \
    --add-param-file="$SITL_PARAM" \
    --out=udp:127.0.0.1:14550 \
    --out=udp:127.0.0.1:14551 \
    --console --map
else
  echo "[AHSC SITL] Starting standalone ArduPilot Rover/Boat (motorboat)..."
  sim_vehicle.py -v Rover -f motorboat \
    --add-param-file="$BASE_PARAM" \
    --add-param-file="$SITL_PARAM" \
    --out=udp:127.0.0.1:14550 \
    --out=udp:127.0.0.1:14551 \
    --console --map
fi
