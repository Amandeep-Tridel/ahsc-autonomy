"""Offline verification tests for NeckLinkBridgeCore and pynltp Cauchy FEC."""

import json
from pathlib import Path
import sys

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros2_ws" / "src" / "usv_vrx_integration"))

necklink_cns = pytest.importorskip("necklink_cns")
from usv_vrx_integration import NeckLinkBridgeCore  # noqa: E402


def test_necklink_bridge_core_banc_v888_and_nltp_fec():
    core = NeckLinkBridgeCore(
        vehicle="usv_t200",
        grid_size=32,
        connectome_weights="banc_v888",
        loom_override_threshold=0.75,
    )

    core.update_imu([0.0, 0.0, 0.15], [0.05, 0.0, 9.81])

    # Synthetic 480x270 RGB sea/horizon frame with an expanding dark looming object
    last_res = None
    for k in range(10):
        frame = np.full((270, 480, 3), 180, dtype=np.uint8)
        frame[140:, :, :] = 70
        half = 10 + k * 8
        cy, cx = 135, 240
        frame[cy - half : cy + half, cx - half : cx + half, :] = 15
        last_res = core.step(frame_2d=frame, speed_m_s=2.8, dt=0.05)

    assert last_res is not None
    status = json.loads(last_res["status_json"])
    required_keys = {
        "mode",
        "loom_score",
        "thin_loom_score",
        "heading_rad",
        "home_distance_m",
        "novelty",
        "cord_min_health",
        "cervical_wire_hex",
        "mavlink_v2_bytes",
        "connectome_weights",
        "nltp_fec_rx_pct",
    }
    assert required_keys.issubset(status.keys())
    assert status["connectome_weights"] == "banc_v888"
    assert len(status["cervical_wire_hex"]) == 8
    assert status["mavlink_v2_bytes"] > 0
    assert np.isfinite(last_res["heading_rad"])
    assert status["nltp_fec_rx_pct"] >= 85.0


def test_necklink_bridge_core_v2_analytic_and_loom_override():
    core = NeckLinkBridgeCore(
        vehicle="usv_t200",
        grid_size=32,
        connectome_weights="v2_analytic",
        loom_override_threshold=0.0,
    )
    frame = np.zeros((64, 64, 3), dtype=np.uint8)
    res = core.step(frame_2d=frame, speed_m_s=1.5, dt=0.05)
    assert res["status"]["connectome_weights"] == "v2_analytic"
    assert res["loom_override"] is True
    assert hasattr(res["twist"], "linear_x") and hasattr(res["twist"], "angular_z")
