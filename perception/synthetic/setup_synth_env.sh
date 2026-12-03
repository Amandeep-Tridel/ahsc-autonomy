#!/usr/bin/env bash
set -euo pipefail

echo "=== [1/4] GPU & System Check ==="
nvidia-smi
lscpu | head -n 15

echo "=== [2/4] Install Headless Blender 4.2 LTS ==="
mkdir -p /content/tools
if [ ! -x /content/tools/blender/blender ]; then
  apt-get update -qq
  apt-get install -y -qq libxrender1 libxi6 libxkbcommon0 libsm6 libgl1 libegl1 libxfixes3 libxxf86vm1 libglu1-mesa ffmpeg xz-utils curl
  # Discover latest Blender 4.2.x Linux x64 tarball automatically
  BLENDER_TAR=$(curl -fsSL https://download.blender.org/release/Blender4.2/ \
    | grep -oE 'blender-4\.2\.[0-9]+-linux-x64\.tar\.xz' | sort -V | tail -n 1)
  if [ -z "$BLENDER_TAR" ]; then
    BLENDER_TAR="blender-4.2.3-linux-x64.tar.xz"
  fi
  echo "Downloading $BLENDER_TAR ..."
  curl -fsSL "https://download.blender.org/release/Blender4.2/${BLENDER_TAR}" -o /tmp/blender.tar.xz
  tar -xf /tmp/blender.tar.xz -C /content/tools
  mv /content/tools/blender-4.2.*-linux-x64 /content/tools/blender
  rm -f /tmp/blender.tar.xz
fi
/content/tools/blender/blender --version

echo "=== [3/4] Install Diffusion, ControlNet, Depth & Verification Stack ==="
pip install -q --upgrade \
  "diffusers>=0.31.0" \
  "transformers>=4.46.0" \
  "accelerate>=1.0.0" \
  "safetensors>=0.4.5" \
  "opencv-python-headless>=4.10.0" \
  "imageio[ffmpeg]" \
  "ultralytics>=8.3.0" \
  "necklink-cns>=3.0.1" \
  "pynltp>=1.6.1"

echo "=== [4/4] Verify PyTorch CUDA + Diffusers + Blender ==="
python3 - <<'PY'
import torch, diffusers, transformers, cv2, ultralytics, necklink_cns, nltp
print("PyTorch:", torch.__version__, "| CUDA:", torch.cuda.is_available(),
      "| GPU:", torch.cuda.get_device_name(0) if torch.cuda.is_available() else "none",
      "| VRAM GB:", round(torch.cuda.get_device_properties(0).total_memory / 1e9, 1) if torch.cuda.is_available() else 0)
print("Diffusers:", diffusers.__version__, "| Transformers:", transformers.__version__)
print("Ultralytics:", ultralytics.__version__, "| NeckLink:", necklink_cns.__version__, "| pynltp:", nltp.__version__)
PY
echo "=== SETUP COMPLETE ==="
