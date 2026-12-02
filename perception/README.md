# AHSC Marine Computer Vision & Optical COLREGs Risk Module

Multi-task maritime perception engine powering day/night situational awareness, optical target bearing estimation, and COLREGs collision-risk scoring on the AHSC backseat edge computer (NVIDIA Jetson Orin).

## Capabilities

1. **Type 1 — Sea-Surface Navigation Buoy Detection (`buoy`)**: `94.07% mAP@50`, `97.51% Precision`.
2. **Type 2 — COLREGs Multi-Class Vessel, Ship & Buoy Detection (`colregs`)**: `66.10% mAP@50`, `82.5% Peak Precision` across commercial ships, motor/fishing craft, sailing vessels, and buoys.
3. **Type 3 — Maritime SAR / Floating Object & Swimmer Detection (`sar`)**: `83.85% mAP@50`, `83.18% Precision`.
4. **Type 4 — Optical Sea-Sky Horizon Attitude & Azimuth Bearing HUD (`horizon`)**: RANSAC horizon line fitting for optical roll/pitch verification (backup cross-check against MRU/IMU), 3-zone sky/water/obstacle segmentation, and relative target bearing angles.
5. **COLREGs (1972) Risk Evaluator (`colregs_risk.py`)**: Evaluates Rule 14 (Head-On), Rule 15/17 (Crossing Give-Way / Stand-On), Rule 18 (Vessel Hierarchy), and SOLAS/IAMSAR SAR priority, estimating monocular CPA/TCPA and feeding `usv_msgs/ObstacleArray` into the ROS 2 fusion stack via `ros2_vision_node.py`.

## Visual Validation Benchmarks

- `../docs/assets/yolo11m_type1_buoy_detection.png`
- `../docs/assets/yolo11m_type2_colregs_vessels.png`
- `../docs/assets/yolo11m_type3_sar_swimmer.png`
- `../docs/assets/yolo11m_type4_horizon_segmentation_hud.png`

## Running Offline Unit Tests

```bash
pytest -v perception/tests/test_colregs_and_vision.py
```
