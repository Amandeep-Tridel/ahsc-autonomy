"""Offline unit tests for AHSC Marine Vision, Optical Horizon, and COLREGs Risk Evaluation."""

import math
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ahsc_vision.colregs_risk import (
    COLREGsRiskEvaluator,
    classify_bearing_sector,
    evaluate_target_risk,
    normalize_bearing,
    resolve_target_category,
)
from ahsc_vision.ros2_vision_node import detection_to_body_obstacle
from ahsc_vision.vision import MarineVisionEngine


def test_bearing_normalization_and_sectors():
    assert normalize_bearing(0.0) == 0.0
    assert normalize_bearing(370.0) == 10.0
    assert normalize_bearing(-370.0) == -10.0
    assert classify_bearing_sector(0.0) == "Dead Ahead (Bow)"
    assert classify_bearing_sector(15.0) == "Starboard Bow"
    assert classify_bearing_sector(-15.0) == "Port Bow"
    assert classify_bearing_sector(45.0) == "Starboard Beam"
    assert classify_bearing_sector(-45.0) == "Port Beam"


def test_colregs_head_on_and_crossing_rules():
    head_on = evaluate_target_risk("Commercial Ship / Ferry", bearing_deg=2.0, est_range_m=45.0, confidence=0.9)
    assert head_on["risk_level"] in ("CRITICAL", "WARNING")
    assert head_on["cpa_estimate_m"] >= 0.0
    assert head_on["tcpa_estimate_s"] > 0.0

    stbd_crossing = evaluate_target_risk("Motor / Fishing Craft", bearing_deg=15.0, est_range_m=60.0, confidence=0.85)
    assert stbd_crossing["sector"] == "Starboard Bow"
    assert stbd_crossing["risk_score"] > 50.0


def test_sar_swimmer_gets_p1_priority():
    mob = evaluate_target_risk("Human / Swimmer in Water", bearing_deg=-8.0, est_range_m=30.0, confidence=0.88)
    assert mob["sar_priority"] == "P1_IMMEDIATE_RESCUE"
    assert mob["risk_level"] == "CRITICAL"


def test_optical_horizon_estimation_on_synthetic_sea_sky():
    # Create a clean synthetic horizon image: bright light-blue sky top half, dark navy sea bottom half
    h, w = 240, 320
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[: h // 2, :, :] = (190, 220, 245)  # Sky
    rgb[h // 2 :, :, :] = (20, 55, 95)     # Sea

    slope, intercept, roll_deg, pitch_offset_pct, sky_mask = MarineVisionEngine.estimate_horizon(rgb)
    assert sky_mask.shape == (h, w)
    assert abs(roll_deg) < 5.0
    assert abs(pitch_offset_pct) < 10.0
    assert math.isfinite(slope) and math.isfinite(intercept)


def test_ros2_body_frame_obstacle_projection():
    # Starboard (+30 deg) target at 100m -> +X = 86.60m, -Y = -50.0m in ROS FLU frame
    evaluator = COLREGsRiskEvaluator()
    det = {
        "id": 7,
        "class_name": "Motor / Fishing Craft",
        "bearing_deg": 30.0,
        "est_range_m": 100.0,
        "confidence": 0.91,
    }
    evaluator.evaluate_detections([det])
    obs = detection_to_body_obstacle(det)
    assert obs["id"] == 7
    assert obs["is_moving"] is True
    assert math.isclose(obs["x"], 86.60, abs_tol=0.05)
    assert math.isclose(obs["y"], -50.00, abs_tol=0.05)
    assert 0.0 <= obs["risk_level"] <= 1.0
    assert resolve_target_category(obs["type"]) == "motor_craft"
