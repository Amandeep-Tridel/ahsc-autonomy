#!/usr/bin/env bash
set -euo pipefail

# Launch ArduPilot Rover/Boat SITL for standalone testing or Gazebo/VRX JSON coupling.
# Usage:
#   ./launch_ardupilot_sitl.sh                 # Standalone motorboat SITL
#   ./launch_ardupilot_sitl.sh gazebo-vrx      # Coupled to Gazebo/VRX ArduPilot plugin
#   ./launch_ardupilot_sitl.sh --headless      # Headless standalone motorboat SITL
#   HEADLESS=1 ./launch_ardupilot_sitl.sh gazebo-vrx

MODE="motorboat"
HEADLESS="${HEADLESS:-0}"
for arg in "$@"; do
  case "$arg" in
    --headless)
      HEADLESS=1
      ;;
    gazebo-vrx|motorboat)
      MODE="$arg"
      ;;
    *)
      echo "ERROR: Unknown argument: $arg"
      exit 1
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE_PARAM="$SCRIPT_DIR/../params/ahsc_aquilon_catamaran.param"
SITL_PARAM="$SCRIPT_DIR/../params/sitl_vrx_boat.param"

UI_FLAGS=()
if [[ "$HEADLESS" != "1" ]]; then
  UI_FLAGS=(--console --map)
fi

if command -v sim_vehicle.py >/dev/null 2>&1; then
  if [[ "$MODE" == "gazebo-vrx" ]]; then
    echo "[AHSC SITL] Starting ArduPilot Rover/Boat coupled to Gazebo/VRX JSON backend..."
    sim_vehicle.py -v Rover -f JSON \
      --add-param-file="$BASE_PARAM" \
      --add-param-file="$SITL_PARAM" \
      --out=udp:127.0.0.1:14550 \
      --out=udp:127.0.0.1:14551 \
      "${UI_FLAGS[@]}"
  else
    echo "[AHSC SITL] Starting standalone ArduPilot Rover/Boat (motorboat)..."
    sim_vehicle.py -v Rover -f motorboat \
      --add-param-file="$BASE_PARAM" \
      --add-param-file="$SITL_PARAM" \
      --out=udp:127.0.0.1:14550 \
      --out=udp:127.0.0.1:14551 \
      "${UI_FLAGS[@]}"
  fi
elif command -v ardurover >/dev/null 2>&1; then
  if [[ "$MODE" == "gazebo-vrx" ]]; then
    echo "[AHSC SITL] sim_vehicle.py not found; starting prebuilt ardurover (JSON backend)..."
    ardurover --model JSON:127.0.0.1 \
      --defaults "$BASE_PARAM,$SITL_PARAM" \
      --home -33.722775,150.673991,0,0 \
      --speedup 1
  else
    echo "[AHSC SITL] sim_vehicle.py not found; starting prebuilt ardurover (motorboat)..."
    ardurover --model motorboat \
      --defaults "$BASE_PARAM,$SITL_PARAM" \
      --home -33.722775,150.673991,0,0 \
      --speedup 1
  fi
else
  echo "ERROR: Neither sim_vehicle.py nor ardurover found on PATH."
  echo "Install ArduPilot Rover SITL and export PATH=\$PATH:\$HOME/ardupilot/Tools/autotest"
  exit 1
fi
