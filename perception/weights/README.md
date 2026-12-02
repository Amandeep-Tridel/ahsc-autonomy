# Marine YOLOv11m Model Weights

To keep this repository lightweight, the three trained YOLOv11m `.pt` checkpoints (~39 MB each, ~116 MB total) are **not** committed directly into Git.

## Checkpoint Registry (Trained on NVIDIA H100 80GB)

| Weight Filename | Mode | Training Dataset | Precision | Recall | mAP@50 | mAP@50-95 |
|---|---|---|---:|---:|---:|---:|
| `yolo11m_ks_buoy.pt` | `buoy` | `ARG-NCTU/KS_Buoy_dataset_2025` | 97.51% | 89.90% | **94.07%** | 64.10% |
| `yolo11m_spscd_vessels.pt` | `colregs` / `horizon` | `SPSCD + Singapore Maritime Dataset + KS_Buoy` | 75.60% *(82.5% peak)* | 60.40% | **66.10%** | 41.60% |
| `yolo11m_afo_sar.pt` | `sar` | `Voxel51/AFO-Aerial_Floating_Objects` (1280 px) | 83.18% | 77.87% | **83.85%** | 37.93% |

## Installing Weights Locally

Copy the checkpoints from [`indian-aman/ocean-buoy-ai`](https://github.com/indian-aman/ocean-buoy-ai) (`weights/*.pt`) into this `perception/weights/` directory:

```bash
# Example: copy from a local clone of ocean-buoy-ai
cp /path/to/ocean-buoy-ai/weights/yolo11m_*.pt perception/weights/
```

Once present, `MarineVisionEngine` loads them lazily on first inference call.
