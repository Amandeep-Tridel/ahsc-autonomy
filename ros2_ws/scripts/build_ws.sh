#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$WS_DIR"

if [[ -x "/usr/local/cuda/bin/nvcc" ]] && ! command -v nvcc >/dev/null 2>&1; then
  export PATH="/usr/local/cuda/bin:$PATH"
fi

CMAKE_ARGS=(-DCMAKE_BUILD_TYPE=Release)
if command -v nvcc >/dev/null 2>&1; then
  echo "[AHSC] CUDA detected ($(nvcc --version | tail -n 1)); enabling CUDA bathymetry kernels."
  CMAKE_ARGS+=(-DCMAKE_CUDA_COMPILER="$(command -v nvcc)")
else
  echo "[AHSC] nvcc not found; building usv_bathymetry with CPU backend."
fi

echo "[AHSC] Building all 11 ROS 2 Jazzy autonomy packages in $WS_DIR..."
colcon build --symlink-install --cmake-args "${CMAKE_ARGS[@]}"
echo "[AHSC] Build complete. Run: source $WS_DIR/install/setup.bash"
