#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$WS_DIR"

echo "[AHSC] Building all ROS 2 Jazzy autonomy packages in $WS_DIR..."
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "[AHSC] Build complete. Run: source $WS_DIR/install/setup.bash"
