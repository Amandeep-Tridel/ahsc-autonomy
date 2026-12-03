#!/usr/bin/env python3
"""8-Flowchart Real VRX Simulation Video Suite + Master Reel Generator.

Runs all 8 AHSC Autonomous Surface Vehicle scenarios inside headless Gazebo Harmonic
(osrf/vrx sydney_regatta) with real ROS 2 Jazzy nodes, smooth world-tracked drone
chase camera, live animated vector flowcharts, telemetry HUDs, keyframes, and a
chapter-slated master MP4 reel.

Usage:
    /usr/bin/python3 scripts/record_flowchart_videos.py
    /usr/bin/python3 scripts/record_flowchart_videos.py --scenarios 6,7,8
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image as PILImage, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "perception"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws" / "src" / "usv_ardupilot_bridge"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws" / "src" / "usv_vrx_integration"))

from ahsc_vision.colregs_risk import evaluate_target_risk  # noqa: E402
from ahsc_vision.vision import MarineVisionEngine  # noqa: E402
from usv_ardupilot_bridge import BridgeConfig, FrontseatState, SafetyArbitrator  # noqa: E402


# ---------------------------------------------------------------------------
# Geometry, Seabed, and Font Helpers
# ---------------------------------------------------------------------------

def wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quat_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def look_at_quat(
    cam_xyz: Tuple[float, float, float], tgt_xyz: Tuple[float, float, float]
) -> Tuple[float, float, float, float]:
    dx = tgt_xyz[0] - cam_xyz[0]
    dy = tgt_xyz[1] - cam_xyz[1]
    dz = tgt_xyz[2] - cam_xyz[2]
    yaw = math.atan2(dy, dx)
    horiz = max(1e-3, math.hypot(dx, dy))
    pitch = math.atan2(-dz, horiz)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def seabed_depth_m(x: float, y: float) -> float:
    d = (
        15.0
        + 4.0 * math.sin(0.06 * x) * math.cos(0.07 * y)
        - 3.0 * math.exp(-((x - 10.0) ** 2 + y ** 2) / 350.0)
        + 3.0 * math.exp(-((x + 15.0) ** 2 + (y + 10.0) ** 2) / 300.0)
    )
    return max(7.5, min(23.5, d))


def depth_to_rgb(depths_2d: np.ndarray) -> np.ndarray:
    h, w = depths_2d.shape
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[:, :, 0] = 14
    rgb[:, :, 1] = 24
    rgb[:, :, 2] = 44
    valid = depths_2d < -0.5
    if np.any(valid):
        d = np.clip((-depths_2d[valid] - 8.0) / 14.0, 0.0, 1.0)
        rgb[valid, 0] = np.clip(245 * (1.0 - d) ** 1.4 + 20 * d, 0, 255).astype(np.uint8)
        rgb[valid, 1] = np.clip(
            220 * (1.0 - 0.55 * d) + 30 * np.sin(d * math.pi), 0, 255
        ).astype(np.uint8)
        rgb[valid, 2] = np.clip(60 + 190 * d, 0, 255).astype(np.uint8)
    return rgb


def load_fonts() -> Dict[str, Any]:
    bold_candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "C:/Windows/Fonts/arialbd.ttf",
    ]
    reg_candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "C:/Windows/Fonts/arial.ttf",
    ]
    bold_path = next((p for p in bold_candidates if os.path.exists(p)), None)
    reg_path = next((p for p in reg_candidates if os.path.exists(p)), None)

    def _f(path: Optional[str], sz: int) -> Any:
        if path:
            try:
                return ImageFont.truetype(path, sz)
            except Exception:
                pass
        try:
            return ImageFont.load_default(size=sz)
        except TypeError:
            return ImageFont.load_default()

    return {
        "title": _f(bold_path, 26),
        "subtitle": _f(reg_path, 15),
        "hdr": _f(bold_path, 14),
        "hud_b": _f(bold_path, 12),
        "hud": _f(reg_path, 11),
        "node_b": _f(bold_path, 10),
        "node": _f(reg_path, 9),
        "edge": _f(bold_path, 8),
    }


# ---------------------------------------------------------------------------
# Animated Flowchart Vector Renderer (480x630 Right Pane)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class FCNode:
    nid: str
    label: str
    nx: float  # normalized center x in [0, 1]
    ny: float  # normalized center y in [0, 1]
    nw: float = 0.28
    nh: float = 0.085
    shape: str = "box"  # "box" | "diamond" | "pill"
    tier_color: Tuple[int, int, int] = (56, 189, 248)


@dataclass(frozen=True)
class FCEdge:
    src: str
    dst: str
    label: str = ""
    bidir: bool = False
    curve_dx: float = 0.0  # horizontal offset for loopbacks/bypasses


@dataclass
class FCDiagram:
    num: int
    slug: str
    title: str
    subtitle: str
    nodes: List[FCNode]
    edges: List[FCEdge]
    node_map: Dict[str, FCNode] = field(init=False)

    def __post_init__(self) -> None:
        self.node_map = {n.nid: n for n in self.nodes}


def build_8_diagrams() -> Dict[int, FCDiagram]:
    """Exact vector equivalents of the 8 AHSC Mermaid architecture flowcharts."""
    return {
        1: FCDiagram(
            num=1,
            slug="01_high_level_architecture",
            title="1. High-Level System Architecture",
            subtitle="3-Tier Frontseat-Backseat Dataflow & Live Topic Hz",
            nodes=[
                FCNode("shore", "Shore OCS\nQGC / Hydro QA", 0.28, 0.08, 0.36, 0.085, "pill", (56, 189, 248)),
                FCNode("comms", "Radio / 4G / E-Stop\nLOS >=6km + LTE", 0.72, 0.08, 0.38, 0.085, "box", (168, 85, 247)),
                FCNode("sensors", "Sensors: RTK-GPS\nIMU, DVL, MBES, LiDAR", 0.50, 0.23, 0.72, 0.085, "box", (34, 197, 94)),
                FCNode("tier1", "Tier 1: ArduPilot\nFrontseat GUIDED/RTL", 0.27, 0.41, 0.38, 0.095, "box", (245, 158, 11)),
                FCNode("tier2", "Tier 2: ROS 2 Jazzy\nEKF|LOS|COLREG|Saf", 0.73, 0.41, 0.38, 0.095, "box", (56, 189, 248)),
                FCNode("vision", "Tier 3: Vision+CNS\nahsc_vision+NeckLink", 0.27, 0.60, 0.38, 0.095, "box", (244, 114, 182)),
                FCNode("cuda", "Tier 3: CUDA Bathy\n512-Beam GPU CUBE", 0.73, 0.60, 0.38, 0.095, "box", (45, 212, 191)),
                FCNode("estop", "Layer 0: Hardwired\nSafety Contactor", 0.27, 0.79, 0.38, 0.085, "box", (239, 68, 68)),
                FCNode("pems", "48V PEMS Power\nLiFePO4 + Genset", 0.73, 0.79, 0.38, 0.085, "box", (234, 179, 8)),
                FCNode("pods", "Twin Rim-Drive Pods\nDifferential Thrust", 0.50, 0.93, 0.64, 0.08, "pill", (74, 222, 128)),
            ],
            edges=[
                FCEdge("shore", "comms", "C2/HUD", bidir=True),
                FCEdge("comms", "tier1", "RC/MAV"),
                FCEdge("comms", "tier2", "ROS2"),
                FCEdge("sensors", "tier1", "RTK/IMU"),
                FCEdge("sensors", "tier2", "LiDAR"),
                FCEdge("sensors", "vision", "Cam"),
                FCEdge("sensors", "cuda", "MBES"),
                FCEdge("tier2", "tier1", "MAVLink2", bidir=True),
                FCEdge("vision", "tier2", "Risk"),
                FCEdge("cuda", "tier2", "Grid"),
                FCEdge("tier1", "estop", "PWM"),
                FCEdge("estop", "pods", "Enable"),
                FCEdge("pems", "pods", "48V"),
            ],
        ),
        2: FCDiagram(
            num=2,
            slug="02_mission_execution_flow",
            title="2. Mission Execution State Machine",
            subtitle="Pre-Arm -> Transit -> Survey -> Avoid -> Infill -> RTB",
            nodes=[
                FCNode("start", "MISSION START", 0.28, 0.07, 0.34, 0.065, "pill", (56, 189, 248)),
                FCNode("check", "Checks OK?", 0.28, 0.19, 0.28, 0.09, "diamond", (250, 204, 21)),
                FCNode("abort", "ABORT / HOLD", 0.76, 0.19, 0.30, 0.07, "box", (239, 68, 68)),
                FCNode("transit", "DEPLOY=TRUE\nTransit to Line", 0.28, 0.32, 0.38, 0.08, "box", (56, 189, 248)),
                FCNode("survey", "SURVEY MODE\nFossen LOS + MBES", 0.28, 0.46, 0.40, 0.085, "box", (34, 197, 94)),
                FCNode("obs", "Obstacle?", 0.77, 0.46, 0.28, 0.095, "diamond", (249, 115, 22)),
                FCNode("avoid", "COLREGs Avoid\n& Rejoin Line", 0.77, 0.61, 0.32, 0.08, "box", (249, 115, 22)),
                FCNode("cov", "Cov > 90%?", 0.28, 0.61, 0.30, 0.095, "diamond", (45, 212, 191)),
                FCNode("infill", "Resurvey Gap\nInfill Line", 0.28, 0.74, 0.34, 0.075, "box", (168, 85, 247)),
                FCNode("rtb", "RETURN TO BASE\nNavigate Home", 0.74, 0.74, 0.34, 0.08, "box", (14, 165, 233)),
                FCNode("sk", "STATION KEEP", 0.74, 0.86, 0.32, 0.07, "box", (56, 189, 248)),
                FCNode("end", "MISSION END", 0.30, 0.93, 0.34, 0.065, "pill", (74, 222, 128)),
            ],
            edges=[
                FCEdge("start", "check"),
                FCEdge("check", "abort", "NO"),
                FCEdge("check", "transit", "YES"),
                FCEdge("transit", "survey"),
                FCEdge("survey", "obs", "Scan"),
                FCEdge("obs", "avoid", "YES"),
                FCEdge("avoid", "survey", "Clear", curve_dx=-0.10),
                FCEdge("survey", "cov", "Lines"),
                FCEdge("cov", "infill", "NO"),
                FCEdge("infill", "survey", "Retry", curve_dx=-0.20),
                FCEdge("cov", "rtb", "YES"),
                FCEdge("rtb", "sk", "Home"),
                FCEdge("sk", "end"),
            ],
        ),
        3: FCDiagram(
            num=3,
            slug="03_bathymetric_pipeline",
            title="3. CUDA Bathymetric Pipeline",
            subtitle="512 Beams @ 5 Hz -> GPU Kernels -> CUBE Grid & QC",
            nodes=[
                FCNode("mbes", "MBES Sonar\n512 Beams @ 5 Hz", 0.30, 0.07, 0.42, 0.075, "pill", (45, 212, 191)),
                FCNode("bf", "1. Beam Forming\n(CUDA Kernel)", 0.30, 0.19, 0.40, 0.075, "box", (56, 189, 248)),
                FCNode("mru", "MRU Motion\nRoll/Pitch/Heave", 0.78, 0.31, 0.32, 0.075, "box", (168, 85, 247)),
                FCNode("mc", "2. Motion Comp\n(CUDA Kernel)", 0.30, 0.31, 0.40, 0.075, "box", (56, 189, 248)),
                FCNode("svp", "SVP Profile\nSound Velocity", 0.78, 0.43, 0.32, 0.075, "box", (168, 85, 247)),
                FCNode("ray", "3. SVP Ray Trace\n(CUDA Refraction)", 0.30, 0.43, 0.40, 0.075, "box", (56, 189, 248)),
                FCNode("geo", "4. Georeferencing\nYaw-Rotated Swath", 0.30, 0.55, 0.42, 0.075, "box", (34, 197, 94)),
                FCNode("out", "5. Outlier Filter\n(CUDA 3-Sigma)", 0.30, 0.67, 0.40, 0.075, "box", (245, 158, 11)),
                FCNode("cube", "6. CUDA CUBE Grid\nLive Depth & Cov", 0.30, 0.79, 0.42, 0.08, "box", (45, 212, 191)),
                FCNode("qc", "QC OK?", 0.78, 0.79, 0.28, 0.09, "diamond", (250, 204, 21)),
                FCNode("cont", "Maintain Speed", 0.30, 0.93, 0.36, 0.065, "pill", (74, 222, 128)),
                FCNode("replan", "Slow / Infill", 0.78, 0.93, 0.30, 0.065, "box", (249, 115, 22)),
            ],
            edges=[
                FCEdge("mbes", "bf"),
                FCEdge("bf", "mc"),
                FCEdge("mru", "mc"),
                FCEdge("mc", "ray"),
                FCEdge("svp", "ray"),
                FCEdge("ray", "geo"),
                FCEdge("geo", "out"),
                FCEdge("out", "cube"),
                FCEdge("cube", "qc"),
                FCEdge("qc", "cont", "YES"),
                FCEdge("qc", "replan", "NO"),
            ],
        ),
        4: FCDiagram(
            num=4,
            slug="04_sensor_fusion_localization",
            title="4. Sensor Fusion & 15-DOF EKF",
            subtitle="GPS-RTK + IMU + Compass + DVL -> Outage Dead-Reckoning",
            nodes=[
                FCNode("gps", "GPS-RTK (10 Hz)\nLat/Lon Position", 0.26, 0.10, 0.38, 0.085, "box", (34, 197, 94)),
                FCNode("imu", "IMU / MRU (100 Hz)\nRoll/Pitch/Yaw/Acc", 0.74, 0.10, 0.38, 0.085, "box", (56, 189, 248)),
                FCNode("comp", "Compass (20 Hz)\nHeading Backup", 0.26, 0.25, 0.38, 0.08, "box", (168, 85, 247)),
                FCNode("dvl", "DVL (5 Hz)\nGround Velocity", 0.74, 0.25, 0.38, 0.08, "box", (45, 212, 191)),
                FCNode("tf", "Coordinate Transform\nLat/Lon->ENU + Lever", 0.50, 0.42, 0.68, 0.085, "box", (250, 204, 21)),
                FCNode("ekf", "15-DOF EKF Node\n(/odometry/filtered)", 0.50, 0.58, 0.68, 0.095, "box", (56, 189, 248)),
                FCNode("out", "Fused Odometry (50 Hz)\n/usv/navigation/odometry", 0.50, 0.74, 0.70, 0.085, "pill", (74, 222, 128)),
                FCNode("nav", "LOS Guidance", 0.20, 0.90, 0.28, 0.075, "box", (34, 197, 94)),
                FCNode("bathy", "CUDA Bathy", 0.50, 0.90, 0.26, 0.075, "box", (45, 212, 191)),
                FCNode("gcs", "Shore GCS", 0.80, 0.90, 0.26, 0.075, "box", (168, 85, 247)),
            ],
            edges=[
                FCEdge("gps", "tf"),
                FCEdge("imu", "tf"),
                FCEdge("comp", "tf"),
                FCEdge("dvl", "tf"),
                FCEdge("tf", "ekf"),
                FCEdge("ekf", "out"),
                FCEdge("out", "nav"),
                FCEdge("out", "bathy"),
                FCEdge("out", "gcs"),
            ],
        ),
        5: FCDiagram(
            num=5,
            slug="05_obstacle_avoidance_colregs",
            title="5. COLREGs Obstacle Avoidance",
            subtitle="LiDAR + Vision + NeckLink + AIS -> CPA/TCPA -> Evasion",
            nodes=[
                FCNode("lidar", "2D LiDAR\nClustered Scan", 0.20, 0.09, 0.30, 0.085, "box", (34, 197, 94)),
                FCNode("cam", "Vision+NeckLink\nahsc_vision+CNS", 0.52, 0.09, 0.30, 0.085, "box", (244, 114, 182)),
                FCNode("ais", "Radar / AIS\nTarget SOG/COG", 0.82, 0.09, 0.26, 0.085, "box", (168, 85, 247)),
                FCNode("fuse", "Track Fusion\n(/usv/safety/obstacles)", 0.50, 0.25, 0.68, 0.08, "box", (56, 189, 248)),
                FCNode("cpa", "Dynamic CPA / TCPA\nThreat Analysis", 0.50, 0.39, 0.62, 0.08, "box", (250, 204, 21)),
                FCNode("risk", "Risk Level?", 0.50, 0.53, 0.34, 0.095, "diamond", (249, 115, 22)),
                FCNode("low", "LOW (Monitor)\nContinue Survey", 0.23, 0.68, 0.36, 0.08, "box", (34, 197, 94)),
                FCNode("high", "HIGH (COLREGs)\nRule 14/15 Stbd", 0.77, 0.68, 0.38, 0.085, "box", (239, 68, 68)),
                FCNode("avoid", "Smooth 88d Evasion\nHysteresis Lock", 0.77, 0.81, 0.38, 0.08, "box", (249, 115, 22)),
                FCNode("ret", "Return to Survey\nFossen LOS Rejoin", 0.50, 0.93, 0.58, 0.07, "pill", (74, 222, 128)),
            ],
            edges=[
                FCEdge("lidar", "fuse"),
                FCEdge("cam", "fuse"),
                FCEdge("ais", "fuse"),
                FCEdge("fuse", "cpa"),
                FCEdge("cpa", "risk"),
                FCEdge("risk", "low", "LOW"),
                FCEdge("risk", "high", "HIGH"),
                FCEdge("high", "avoid"),
                FCEdge("low", "ret"),
                FCEdge("avoid", "ret", "Clear"),
            ],
        ),
        6: FCDiagram(
            num=6,
            slug="06_power_management",
            title="6. Series-Hybrid Power (PEMS)",
            subtitle="Real C++ power_management SOC Discharge & Load Shedding",
            nodes=[
                FCNode("batt", "48V LiFePO4 + Genset\nLive SOC / Voltage", 0.50, 0.08, 0.68, 0.085, "pill", (34, 197, 94)),
                FCNode("pems", "power_management Node\n(/usv/power/mode)", 0.50, 0.23, 0.66, 0.085, "box", (56, 189, 248)),
                FCNode("check", "SOC Level?", 0.50, 0.38, 0.34, 0.095, "diamond", (250, 204, 21)),
                FCNode("norm", "NORMAL (>60%)\n2.6 m/s | MBES ON", 0.25, 0.55, 0.40, 0.09, "box", (34, 197, 94)),
                FCNode("econ", "ECONOMY (40-60%)\n1.8 m/s | Hybrid", 0.75, 0.55, 0.40, 0.09, "box", (56, 189, 248)),
                FCNode("lowp", "LOW_POWER (20-40%)\n1.2 m/s | SBES Only", 0.25, 0.72, 0.40, 0.09, "box", (245, 158, 11)),
                FCNode("crit", "CRITICAL (<20%)\nAbort -> Shed Loads", 0.75, 0.72, 0.40, 0.09, "box", (239, 68, 68)),
                FCNode("rtb", "RETURN TO BASE\nSafe Home Recovery", 0.50, 0.90, 0.62, 0.08, "pill", (14, 165, 233)),
            ],
            edges=[
                FCEdge("batt", "pems"),
                FCEdge("pems", "check"),
                FCEdge("check", "norm", ">60%"),
                FCEdge("check", "econ", "40-60%"),
                FCEdge("check", "lowp", "20-40%"),
                FCEdge("check", "crit", "<20%"),
                FCEdge("crit", "rtb", "Abort"),
                FCEdge("lowp", "rtb", "Reserve", curve_dx=0.05),
            ],
        ),
        7: FCDiagram(
            num=7,
            slug="07_comms_telemetry",
            title="7. Multi-Mode Comms & pynltp FEC",
            subtitle="Radio / 4G Failover + RS(12,8) Cauchy FEC + Buffer/RTB",
            nodes=[
                FCNode("mgr", "Telemetry Manager\nP1:C2 | P2:Nav | P3:MBES", 0.50, 0.08, 0.72, 0.085, "pill", (56, 189, 248)),
                FCNode("nltp", "pynltp RS(12,8) FEC\nGF(2^8) + AEAD", 0.50, 0.22, 0.66, 0.085, "box", (45, 212, 191)),
                FCNode("health", "Link Health?", 0.50, 0.37, 0.36, 0.095, "diamond", (250, 204, 21)),
                FCNode("good", "GOOD (Primary RF)\n15-20km | Full Stream", 0.24, 0.54, 0.40, 0.09, "box", (34, 197, 94)),
                FCNode("poor", "POOR (4G Backup)\nDegraded | Shed Bulk", 0.76, 0.54, 0.40, 0.09, "box", (245, 158, 11)),
                FCNode("lost", "LOST (Autonomous)\nBuffer Logs Locally", 0.24, 0.72, 0.40, 0.09, "box", (239, 68, 68)),
                FCNode("rtb", "RTB Watchdog\nNavigate Home", 0.76, 0.72, 0.40, 0.09, "box", (14, 165, 233)),
                FCNode("flush", "Reconnect & Flush\nBuffered Telemetry", 0.50, 0.90, 0.64, 0.08, "pill", (74, 222, 128)),
            ],
            edges=[
                FCEdge("mgr", "nltp"),
                FCEdge("nltp", "health"),
                FCEdge("health", "good", "GOOD"),
                FCEdge("health", "poor", "POOR"),
                FCEdge("health", "lost", "LOST"),
                FCEdge("lost", "rtb", "Timeout"),
                FCEdge("lost", "flush", "Link OK"),
                FCEdge("rtb", "flush", "Link OK"),
                FCEdge("poor", "flush", "Recover"),
            ],
        ),
        8: FCDiagram(
            num=8,
            slug="08_safety_emergency",
            title="8. Safety, Watchdog & Emergency",
            subtitle="safety_monitor_node + SafetyArbitrator Fault Injection",
            nodes=[
                FCNode("mon", "Always-Active Monitors\nFrontseat|ROS2|PEMS", 0.50, 0.08, 0.72, 0.085, "pill", (56, 189, 248)),
                FCNode("eval", "Severity Eval?", 0.50, 0.23, 0.36, 0.095, "diamond", (250, 204, 21)),
                FCNode("ok", "OK\nNormal Ops", 0.16, 0.39, 0.24, 0.08, "box", (34, 197, 94)),
                FCNode("warn", "WARNING\nAlert GCS", 0.42, 0.39, 0.24, 0.08, "box", (234, 179, 8)),
                FCNode("err", "ERROR\nDegraded 50%", 0.68, 0.39, 0.24, 0.08, "box", (249, 115, 22)),
                FCNode("crit", "CRITICAL\nEmergency!", 0.88, 0.39, 0.20, 0.08, "box", (239, 68, 68)),
                FCNode("arb", "SafetyArbitrator\nFault Branch", 0.50, 0.56, 0.56, 0.085, "box", (239, 68, 68)),
                FCNode("e1", "Collision Imminent\nEMERGENCY STOP\n(0 N Thrusters)", 0.18, 0.78, 0.29, 0.12, "box", (239, 68, 68)),
                FCNode("e2", "Lost Comms+LowBatt\nRETURN TO BASE\n(Frontseat RTL)", 0.50, 0.78, 0.29, 0.12, "box", (14, 165, 233)),
                FCNode("e3", "System Failure\nSTATION KEEP\n(Safe Hold)", 0.82, 0.78, 0.29, 0.12, "box", (168, 85, 247)),
            ],
            edges=[
                FCEdge("mon", "eval"),
                FCEdge("eval", "ok", "OK"),
                FCEdge("eval", "warn", "WARN"),
                FCEdge("eval", "err", "ERR"),
                FCEdge("eval", "crit", "CRIT"),
                FCEdge("crit", "arb"),
                FCEdge("arb", "e1", "Col"),
                FCEdge("arb", "e2", "Com/Bat"),
                FCEdge("arb", "e3", "SysFail"),
            ],
        ),
    }


def _draw_arrow(
    draw: ImageDraw.ImageDraw,
    p0: Tuple[int, int],
    p1: Tuple[int, int],
    color: Tuple[int, int, int, int],
    width: int,
    label: str,
    font: Any,
    curve_dx: float = 0.0,
    pane_w: int = 480,
) -> None:
    if abs(curve_dx) > 1e-3:
        cx = int((p0[0] + p1[0]) * 0.5 + curve_dx * pane_w)
        cy = int((p0[1] + p1[1]) * 0.5)
        draw.line([p0, (cx, p0[1]), (cx, p1[1]), p1], fill=color, width=width)
        tip_from = (cx, p1[1])
        lbl_pos = (cx, cy)
    else:
        draw.line([p0, p1], fill=color, width=width)
        tip_from = p0
        lbl_pos = ((p0[0] + p1[0]) // 2, (p0[1] + p1[1]) // 2)

    dx = p1[0] - tip_from[0]
    dy = p1[1] - tip_from[1]
    ang = math.atan2(dy, dx)
    hlen = 7 + width
    a1 = ang + 2.65
    a2 = ang - 2.65
    draw.polygon(
        [
            p1,
            (p1[0] + int(hlen * math.cos(a1)), p1[1] + int(hlen * math.sin(a1))),
            (p1[0] + int(hlen * math.cos(a2)), p1[1] + int(hlen * math.sin(a2))),
        ],
        fill=color,
    )
    if label:
        tw = len(label) * 5 + 6
        lx, ly = lbl_pos
        draw.rectangle([lx - tw // 2, ly - 7, lx + tw // 2, ly + 7], fill=(12, 20, 36, 230))
        draw.text((lx - tw // 2 + 3, ly - 5), label, fill=color, font=font)


def render_flowchart_pane(
    diag: FCDiagram,
    active_nodes: Sequence[str],
    active_edges: Sequence[Tuple[str, str]],
    sim_t: float,
    fonts: Dict[str, Any],
    pane_w: int = 480,
    pane_h: int = 630,
) -> PILImage.Image:
    """Render the right-hand animated flowchart pane with glowing active nodes/edges."""
    img = PILImage.new("RGBA", (pane_w, pane_h), (11, 18, 34, 255))
    d = ImageDraw.Draw(img)

    # Header strip
    d.rectangle([0, 0, pane_w, 56], fill=(15, 25, 46, 255))
    d.line([(0, 56), (pane_w, 56)], fill=(56, 189, 248, 200), width=2)
    d.text((12, 8), diag.title, fill=(224, 242, 254, 255), font=fonts["hdr"])
    d.text((12, 30), diag.subtitle, fill=(148, 163, 184, 255), font=fonts["hud"])

    top_y = 64
    usable_h = pane_h - top_y - 12
    pulse = 0.5 + 0.5 * math.sin(sim_t * 6.0)
    active_node_set = set(active_nodes)
    active_edge_set = set(active_edges)

    def _center(node: FCNode) -> Tuple[int, int]:
        return int(node.nx * pane_w), int(top_y + node.ny * usable_h)

    # Edges first
    for edge in diag.edges:
        n0 = diag.node_map[edge.src]
        n1 = diag.node_map[edge.dst]
        c0 = _center(n0)
        c1 = _center(n1)
        is_act = (edge.src, edge.dst) in active_edge_set
        dx = c1[0] - c0[0]
        dy = c1[1] - c0[1]
        if abs(dy) >= abs(dx) * 0.6:
            y_off0 = int(n0.nh * usable_h * 0.5) * (1 if dy >= 0 else -1)
            y_off1 = int(n1.nh * usable_h * 0.5) * (-1 if dy >= 0 else 1)
            p0 = (c0[0], c0[1] + y_off0)
            p1 = (c1[0], c1[1] + y_off1)
        else:
            x_off0 = int(n0.nw * pane_w * 0.5) * (1 if dx >= 0 else -1)
            x_off1 = int(n1.nw * pane_w * 0.5) * (-1 if dx >= 0 else 1)
            p0 = (c0[0] + x_off0, c0[1])
            p1 = (c1[0] + x_off1, c1[1])

        if is_act:
            col = (int(56 + 180 * pulse), 245, int(140 + 80 * pulse), 255)
            w = 3
        else:
            col = (71, 85, 105, 220)
            w = 2
        _draw_arrow(d, p0, p1, col, w, edge.label, fonts["edge"], edge.curve_dx, pane_w)

    # Nodes on top
    for node in diag.nodes:
        cx, cy = _center(node)
        hw = int(node.nw * pane_w * 0.5)
        hh = int(node.nh * usable_h * 0.5)
        is_act = node.nid in active_node_set
        tc = node.tier_color

        if is_act:
            glow_pad = 4 + int(3 * pulse)
            glow_col = (tc[0], tc[1], tc[2], int(95 + 90 * pulse))
            fill_col = (
                min(255, int(tc[0] * 0.42 + 20)),
                min(255, int(tc[1] * 0.42 + 24)),
                min(255, int(tc[2] * 0.42 + 34)),
                255,
            )
            outline_col = (255, 255, 255, 255)
            outline_w = 2
        else:
            glow_pad = 0
            glow_col = (0, 0, 0, 0)
            fill_col = (20, 31, 56, 245)
            outline_col = (tc[0], tc[1], tc[2], 140)
            outline_w = 1

        if node.shape == "diamond":
            if is_act:
                gpts = [
                    (cx, cy - hh - glow_pad),
                    (cx + hw + glow_pad, cy),
                    (cx, cy + hh + glow_pad),
                    (cx - hw - glow_pad, cy),
                ]
                d.polygon(gpts, fill=glow_col)
            pts = [(cx, cy - hh), (cx + hw, cy), (cx, cy + hh), (cx - hw, cy)]
            d.polygon(pts, fill=fill_col, outline=outline_col, width=outline_w)
        else:
            rad = hh if node.shape == "pill" else 7
            if is_act:
                d.rounded_rectangle(
                    [cx - hw - glow_pad, cy - hh - glow_pad, cx + hw + glow_pad, cy + hh + glow_pad],
                    radius=rad + 3,
                    fill=glow_col,
                )
            d.rounded_rectangle(
                [cx - hw, cy - hh, cx + hw, cy + hh],
                radius=rad,
                fill=fill_col,
                outline=outline_col,
                width=outline_w,
            )

        lines = node.label.split("\n")
        line_h = 12
        start_y = cy - (len(lines) * line_h) // 2 + 1
        txt_col = (255, 255, 255, 255) if is_act else (203, 213, 225, 255)
        fnt = fonts["node_b"] if is_act else fonts["node"]
        for idx, line in enumerate(lines):
            bbox = d.textbbox((0, 0), line, font=fnt)
            tw = bbox[2] - bbox[0]
            d.text((cx - tw // 2, start_y + idx * line_h), line, fill=txt_col, font=fnt)

    d.line([(0, 0), (0, pane_h)], fill=(56, 189, 248, 220), width=2)
    return img.convert("RGB")


# ---------------------------------------------------------------------------
# Custom WAM-V URDF & VRX Launch Provisioning
# ---------------------------------------------------------------------------

def ensure_vrx_custom_launch() -> Path:
    custom_dir = Path("/content/custom_wamv")
    custom_dir.mkdir(parents=True, exist_ok=True)
    egl_dir = Path("/tmp/egl_nv")
    egl_dir.mkdir(parents=True, exist_ok=True)
    (egl_dir / "10_nvidia.json").write_text(
        '{"file_format_version":"1.0.0","ICD":{"library_path":"/usr/lib64-nvidia/libEGL_nvidia.so.0"}}',
        encoding="utf-8",
    )

    urdf_path = custom_dir / "wamv_seatrial.urdf"
    launch_path = custom_dir / "seatrial_vrx.launch.py"
    if urdf_path.exists() and launch_path.exists():
        return launch_path

    comp_xacro = r"""<?xml version="1.0"?>
<robot xmlns:xacro="http://ros.org/wiki/xacro" name="wam-v-components">
  <xacro:macro name="yaml_components">
    <xacro:include filename="$(find wamv_gazebo)/urdf/components/wamv_gps.xacro"/>
    <xacro:include filename="$(find wamv_gazebo)/urdf/components/wamv_imu.xacro"/>

    <xacro:wamv_gps name="gps_wamv" x="-0.85" y="0.0" z="1.3"/>
    <xacro:wamv_imu name="imu_wamv" x="0.3" y="-0.2" z="1.3"/>

    <link name="${namespace}/front_cam_link">
      <visual name="front_cam_vis"><geometry><box size="0.08 0.10 0.06"/></geometry></visual>
      <inertial><mass value="0.05"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial>
    </link>
    <joint name="${namespace}/base_to_front_cam_joint" type="fixed">
      <origin xyz="0.85 0.0 1.55" rpy="0 0.12 0"/>
      <parent link="${namespace}/base_link"/>
      <child link="${namespace}/front_cam_link"/>
    </joint>
    <gazebo reference="${namespace}/front_cam_link">
      <sensor type="camera" name="front_left_camera_sensor">
        <update_rate>10.0</update_rate>
        <camera name="front_camera">
          <horizontal_fov>1.22</horizontal_fov>
          <image><width>480</width><height>270</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>400.0</far></clip>
        </camera>
      </sensor>
    </gazebo>

    <link name="${namespace}/lidar_2d_link">
      <visual name="lidar_2d_visual"><geometry><cylinder radius="0.04" length="0.08"/></geometry></visual>
      <inertial><mass value="0.1"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial>
    </link>
    <joint name="${namespace}/base_to_lidar_2d_joint" type="fixed">
      <origin xyz="1.4 0.0 1.6" rpy="0 0 0"/>
      <parent link="${namespace}/base_link"/>
      <child link="${namespace}/lidar_2d_link"/>
    </joint>
    <gazebo reference="${namespace}/lidar_2d_link">
      <sensor type="gpu_lidar" name="lidar_2d_sensor">
        <update_rate>10.0</update_rate>
        <ray>
          <scan>
            <horizontal><samples>181</samples><resolution>1</resolution><min_angle>-2.0944</min_angle><max_angle>2.0944</max_angle></horizontal>
            <vertical><samples>1</samples><resolution>1</resolution><min_angle>0.0</min_angle><max_angle>0.0</max_angle></vertical>
          </scan>
          <range><min>1.5</min><max>45.0</max><resolution>0.02</resolution></range>
        </ray>
      </sensor>
    </gazebo>
  </xacro:macro>
</robot>
"""
    (custom_dir / "wamv_seatrial_components.xacro").write_text(comp_xacro, encoding="utf-8")

    xacro_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /content/vrx_ws/install/setup.bash && "
        "xacro /content/vrx_ws/src/vrx/vrx_urdf/wamv_gazebo/urdf/wamv_gazebo.urdf.xacro "
        "namespace:=wamv locked:=true thruster_config:=H yaml_component_generation:=true "
        f"component_xacro_file:={custom_dir / 'wamv_seatrial_components.xacro'} > {urdf_path}"
    )
    res = subprocess.run(["bash", "-lc", xacro_cmd], text=True, capture_output=True)
    if res.returncode != 0:
        raise RuntimeError(f"Failed to generate WAM-V URDF: {res.stderr}")

    launch_py = f"""from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import vrx_gz.launch
from vrx_gz.model import Model

def launch(context, *args, **kwargs):
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    m = Model('wamv', 'wam-v', [-460.0, 215.0, 0.0, 0.0, 0.0, 0.0])
    m.set_urdf('{urdf_path}')
    procs = []
    procs.extend(vrx_gz.launch.simulation('sydney_regatta', headless, False, ''))
    procs.extend(vrx_gz.launch.spawn('full', 'sydney_regatta', [m], 'wamv'))
    procs.extend(vrx_gz.launch.competition_bridges('sydney_regatta', False))
    return procs

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='True'),
        OpaqueFunction(function=launch),
    ])
"""
    launch_path.write_text(launch_py, encoding="utf-8")
    return launch_path


def cleanup_processes() -> None:
    subprocess.run(
        "pkill -9 -f 'gz|ruby|parameter_bridge|vrx_topic_bridge|survey_controller|"
        "obstacle_avoidance|safety_monitor|power_management|bathymetry_node|"
        "necklink_reflex|ekf_node|seatrial_vrx' 2>/dev/null || true",
        shell=True,
    )
    time.sleep(1.0)


# ---------------------------------------------------------------------------
# Unified Scenario Runner (Real VRX + ROS 2 Nodes + Animated Flowchart)
# ---------------------------------------------------------------------------

def run_single_scenario(
    scen_id: int,
    diagram: FCDiagram,
    out_dir: Path,
    launch_path: Path,
    fonts: Dict[str, Any],
) -> Dict[str, Any]:
    import gz.msgs10.boolean_pb2 as bool_pb2
    import gz.msgs10.entity_factory_pb2 as ef_pb2
    import gz.msgs10.pose_pb2 as pose_pb2
    import gz.msgs10.twist_pb2 as twist_pb2
    import gz.transport13 as gt
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
    from nav_msgs.msg import Odometry, Path as NavPath
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, Imu, NavSatFix
    from std_msgs.msg import Bool, Float64, String
    from usv_msgs.msg import (
        BathymetricGrid,
        BatteryStatus,
        MBESPing,
        MRUData,
        MissionStatus,
        ObstacleArray,
        SVPData,
    )

    cleanup_processes()
    log_dir = out_dir / "logs" / f"scen_{scen_id:02d}"
    frames_dir = out_dir / f"frames_{scen_id:02d}"
    shutil.rmtree(frames_dir, ignore_errors=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    frames_dir.mkdir(parents=True, exist_ok=True)

    env = os.environ.copy()
    env["DISPLAY"] = ""
    env["LD_LIBRARY_PATH"] = f"/usr/lib64-nvidia:{env.get('LD_LIBRARY_PATH', '')}".rstrip(":")
    env["__EGL_VENDOR_LIBRARY_FILENAMES"] = "/tmp/egl_nv/10_nvidia.json"

    procs: List[subprocess.Popen[Any]] = []
    open_logs: List[Any] = []

    def spawn_bg(cmd: List[str], log_name: str) -> subprocess.Popen[Any]:
        lf = open(log_dir / log_name, "w", encoding="utf-8")
        open_logs.append(lf)
        p = subprocess.Popen(
            cmd,
            env=env,
            stdout=lf,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            stdin=subprocess.DEVNULL,
        )
        procs.append(p)
        return p

    # 1. Start VRX Sydney Regatta headlessly
    spawn_bg(["ros2", "launch", str(launch_path), "headless:=True"], "vrx_sim.log")

    # Wait for /clock
    gz_node = gt.Node()
    t_wait = time.time()
    clock_ok = False
    while time.time() - t_wait < 45.0:
        chk = subprocess.run(
            ["bash", "-lc", "timeout 2 ros2 topic echo /clock --once >/dev/null 2>&1"],
            env=env,
        )
        if chk.returncode == 0:
            clock_ok = True
            break
        time.sleep(1.0)
    if not clock_ok:
        raise RuntimeError(f"Scenario {scen_id}: VRX /clock failed to appear within 45s")

    spawn_enu = (-30.0, -18.0)
    gz_ox = -460.0 - spawn_enu[0]
    gz_oy = 215.0 - spawn_enu[1]

    def spawn_sdf(sdf_str: str) -> None:
        ef = ef_pb2.EntityFactory()
        ef.sdf = sdf_str
        gz_node.request("/world/sydney_regatta/create", ef, ef_pb2.EntityFactory, bool_pb2.Boolean, 4000)

    # Spawn 800x630 chase drone camera directly behind WAM-V
    dx0, dy0 = gz_ox + spawn_enu[0] - 10.5, gz_oy + spawn_enu[1] - 3.8
    spawn_sdf(
        f"""<sdf version="1.8"><model name="chase_drone"><static>true</static>
      <pose>{dx0:.2f} {dy0:.2f} 4.6 0 0.30 0.34</pose>
      <link name="link"><gravity>false</gravity>
        <sensor name="chase_cam" type="camera"><always_on>true</always_on><update_rate>20</update_rate>
          <topic>/chase_drone/image</topic>
          <camera><horizontal_fov>1.15</horizontal_fov><image><width>800</width><height>630</height><format>R8G8B8</format></image><clip><near>0.1</near><far>500</far></clip></camera>
        </sensor>
      </link></model></sdf>"""
    )

    buoys_enu: List[Tuple[float, float]] = []
    has_crossing_vessel = scen_id in (5,)
    if scen_id in (2, 5):
        bx, by = (2.0, -8.0) if scen_id == 2 else (-2.0, -18.0)
        buoys_enu.append((bx, by))
        spawn_sdf(
            f"""<sdf version="1.8"><model name="fc_buoy_1"><static>true</static>
          <pose>{gz_ox + bx:.2f} {gz_oy + by:.2f} 0.3 0 0 0</pose>
          <link name="link">
            <collision name="c"><geometry><cylinder><radius>0.85</radius><length>3.0</length></cylinder></geometry></collision>
            <visual name="v1"><geometry><cylinder><radius>0.85</radius><length>2.6</length></cylinder></geometry><material><ambient>1 0.35 0 1</ambient><diffuse>1 0.35 0 1</diffuse></material></visual>
            <visual name="v2"><pose>0 0 1.5 0 0 0</pose><geometry><sphere><radius>0.42</radius></sphere></geometry><material><ambient>1 0.1 0 1</ambient><diffuse>1 0.1 0 1</diffuse><emissive>0.5 0.05 0 1</emissive></material></visual>
          </link></model></sdf>"""
        )

    if has_crossing_vessel:
        spawn_sdf(
            f"""<sdf version="1.8"><model name="crossing_vessel"><static>false</static>
          <pose>{gz_ox - 6.0:.2f} {gz_oy + 12.0:.2f} 0.2 0 0 -1.5708</pose>
          <link name="hull"><gravity>false</gravity>
            <inertial><mass>500</mass><inertia><ixx>200</ixx><iyy>800</iyy><izz>800</izz></inertia></inertial>
            <collision name="c"><geometry><box><size>5.2 2.0 2.4</size></box></geometry></collision>
            <visual name="hull_vis"><geometry><box><size>5.2 2.0 0.9</size></box></geometry><material><ambient>0.12 0.28 0.62 1</ambient><diffuse>0.12 0.28 0.62 1</diffuse></material></visual>
            <visual name="cabin"><pose>-0.3 0 1.0 0 0 0</pose><geometry><box><size>2.2 1.6 1.5</size></box></geometry><material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>
          </link>
          <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
            <initial_linear>0 0 0</initial_linear><initial_angular>0 0 0</initial_angular>
          </plugin></model></sdf>"""
        )

    # 2. Launch ROS 2 bridges and scenario-required AHSC nodes
    spawn_bg(
        ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "/chase_drone/image@sensor_msgs/msg/Image[gz.msgs.Image"],
        "drone_bridge.log",
    )
    spawn_bg(
        ["ros2", "run", "usv_vrx_integration", "vrx_topic_bridge_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "use_direct_thrusters:=true"],
        "bridge.log",
    )

    survey_args = (
        ["-p", "survey_area_x:=52.0", "-p", "survey_area_y:=36.0", "-p", "survey_spacing:=16.0", "-p", "survey_speed:=2.8", "-p", "waypoint_radius:=5.0", "-p", "lookahead_dist:=8.0", "-p", "home_x:=-16.0", "-p", "home_y:=-8.0"]
        if scen_id == 2
        else ["-p", "survey_area_x:=80.0", "-p", "survey_area_y:=56.0", "-p", "survey_spacing:=18.0", "-p", "survey_speed:=2.6", "-p", "waypoint_radius:=5.5", "-p", "lookahead_dist:=10.0", "-p", "home_x:=-30.0", "-p", "home_y:=-18.0"]
    )
    spawn_bg(
        ["ros2", "run", "usv_control", "survey_controller", "--ros-args", "-p", "use_sim_time:=true", "-p", "enable_rtb:=true", *survey_args, "-r", "/usv/control/cmd_vel:=/usv/control/survey_cmd_vel"],
        "survey.log",
    )

    if scen_id in (1, 2, 5):
        spawn_bg(
            ["ros2", "run", "usv_obstacle", "obstacle_avoidance_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "safety_radius:=11.0", "-p", "critical_radius:=4.0", "-p", "avoidance_speed:=2.2", "-p", "forward_sector_deg:=55.0", "-p", "release_bearing_deg:=88.0", "-r", "/usv/sensors/lidar:=/wamv/sensors/lidars/lidar_2d_sensor/scan", "-r", "/usv/control/cmd_vel:=/usv/control/avoid_cmd_vel"],
            "obstacle.log",
        )

    if scen_id in (1, 2, 3, 6):
        bathy_params = (
            ["-p", "grid_origin_x:=-30.0", "-p", "grid_origin_y:=-24.0", "-p", "grid_resolution:=0.5", "-p", "grid_width:=120", "-p", "grid_height:=96"]
            if scen_id == 3
            else ["-p", "grid_origin_x:=-45.0", "-p", "grid_origin_y:=-30.0", "-p", "grid_resolution:=0.5", "-p", "grid_width:=180", "-p", "grid_height:=120"]
        )
        spawn_bg(
            ["ros2", "run", "usv_bathymetry", "bathymetry_node", "--ros-args", "-p", "use_sim_time:=true", *bathy_params],
            "bathy.log",
        )

    if scen_id in (1, 5):
        spawn_bg(
            ["ros2", "run", "usv_vrx_integration", "necklink_reflex_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "vehicle:=usv_t200", "-p", "connectome_weights:=banc_v888"],
            "necklink.log",
        )

    if scen_id == 4:
        ekf_yaml = str(REPO_ROOT / "ros2_ws" / "src" / "usv_navigation" / "config" / "ekf_params.yaml")
        spawn_bg(
            ["ros2", "run", "robot_localization", "ekf_node", "--ros-args", "--params-file", ekf_yaml, "-p", "use_sim_time:=true"],
            "ekf.log",
        )

    if scen_id == 6:
        spawn_bg(
            ["ros2", "run", "usv_safety", "power_management", "--ros-args", "-p", "use_sim_time:=true", "-p", "update_rate:=2.0", "-p", "discharge_rate:=1.6", "-p", "auto_reset_soc:=false"],
            "power.log",
        )

    if scen_id in (1, 5, 8):
        spawn_bg(
            ["ros2", "run", "usv_safety", "safety_monitor_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "geofence_radius:=500.0", "-p", "collision_threshold:=10.0"],
            "safety.log",
        )

    time.sleep(2.5)

    durations = {1: 35.0, 2: 36.0, 3: 35.0, 4: 35.0, 5: 36.0, 6: 35.0, 7: 35.0, 8: 35.0}
    max_sim_s = durations[scen_id]
    kf_times = {1: 12.0, 2: 20.0, 3: 18.0, 4: 18.0, 5: 14.0, 6: 22.0, 7: 15.0, 8: 17.5}

    # Optional pynltp Cauchy FEC codec for Scenario 7
    nltp_codec = None
    if scen_id == 7:
        import nltp
        nltp_codec = nltp.ReedSolomonGF256Codec(
            n_channels=4,
            obs_mean=np.array([0.3, 0.2, 0.0, 15.0], dtype=np.float64),
            obs_std=np.array([0.4, 0.3, 2.0, 20.0], dtype=np.float64),
            k_data=8,
            m_parity=4,
        )

    class FlowchartOrchestrator(Node):
        def __init__(self) -> None:
            super().__init__(f"fc_orchestrator_{scen_id:02d}")
            self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            self.wall_start = time.time()
            self.sim_t0: Optional[float] = None
            self.sim_t = 0.0
            self.done = False
            self.lat0: Optional[float] = None
            self.lon0: Optional[float] = None
            self.enu_x, self.enu_y = spawn_enu
            self.roll = self.pitch = self.yaw = self.wz = self.speed_mps = 0.0
            self.smooth_x, self.smooth_y, self.smooth_yaw = spawn_enu[0], spawn_enu[1], 0.0
            self.prev_enu: Optional[Tuple[float, float]] = None
            self.prev_gps_t: Optional[float] = None
            self.left_thrust = 0.0
            self.right_thrust = 0.0

            self.survey_cmd: Optional[TwistStamped] = None
            self.avoid_cmd: Optional[TwistStamped] = None
            self.avoid_active = False
            self.avoid_cpa = 999.0
            self.mission_state = "SURVEY"
            self.wp_completed = 0
            self.wp_total = 7

            # Topic rate counters for Scenario 1
            self.msg_counts: Dict[str, int] = {
                "gps": 0, "imu": 0, "lidar": 0, "cam": 0, "bathy": 0, "necklink": 0, "thrust": 0
            }
            self.bathy_pts = 0
            self.bathy_cells = 0
            self.bathy_cov = 0.0
            self.bathy_rgb: Optional[np.ndarray] = None
            self.last_mbes_t = -1.0
            self.last_svp_t = -10.0

            self.front_rgb: Optional[np.ndarray] = None
            self.horizon_info: Optional[Tuple[float, float, float, float]] = None
            self.necklink_st: Dict[str, Any] = {"mode": "INIT", "loom_score": 0.0, "cervical_wire_hex": "00000000"}

            # Scenario 4 EKF vs raw noisy GPS
            self.raw_gps_pts: List[Tuple[float, float]] = []
            self.ekf_pts: List[Tuple[float, float]] = []
            self.true_pts: List[Tuple[float, float]] = []
            self.gps_outage_active = False
            self.rng = np.random.default_rng(100 + scen_id)

            # Scenario 5 crossing vessel
            self.vessel_pub = gz_node.advertise("/model/crossing_vessel/cmd_vel", twist_pb2.Twist) if has_crossing_vessel else None
            self.vessel_enu = [-6.0, 12.0]

            # Scenario 6 power management
            self.soc_pct = 100.0
            self.batt_v = 48.0
            self.power_mode = "NORMAL"

            # Scenario 7 comms + pynltp
            self.link_state = "GOOD"
            self.nltp_sent = 0
            self.nltp_rec = 0
            self.nltp_rx_pct = 100.0
            self.comms_buffer: List[float] = []
            self.last_fec_t = -1.0

            # Scenario 8 safety + SafetyArbitrator
            self.safety_state = "OK"
            self.arbitrator = SafetyArbitrator(BridgeConfig(max_surge_mps=2.8, max_yaw_rate_rps=0.65))
            self.emergency_branch = "NONE"

            self.states_visited: List[str] = []
            self.frame_count = 0
            self.kf_saved = False
            self.last_frame_pil: Optional[PILImage.Image] = None

            self.odom_pub = self.create_publisher(Odometry, "/usv/navigation/odometry", qos_profile_sensor_data)
            self.cmd_pub = self.create_publisher(TwistStamped, "/usv/control/cmd_vel", 10)
            self.mbes_pub = self.create_publisher(MBESPing, "/usv/sensors/mbes", qos_profile_sensor_data)
            self.mru_pub = self.create_publisher(MRUData, "/usv/sensors/mru", qos_profile_sensor_data)
            self.svp_pub = self.create_publisher(SVPData, "/usv/sensors/svp", qos_profile_sensor_data)
            self.estop_pub = self.create_publisher(Bool, "/usv/safety/emergency", 10)

            # Scenario 4 EKF input publishers
            self.ekf_gps_pub = self.create_publisher(PoseWithCovarianceStamped, "/usv/sensors/gps/pose", 10)
            self.ekf_wheel_pub = self.create_publisher(Odometry, "/usv/navigation/wheel_odom", 10)
            self.ekf_imu_pub = self.create_publisher(Imu, "/usv/sensors/imu", 10)

            self.create_subscription(Clock, "/clock", self._on_clock, 10)
            self.create_subscription(NavSatFix, "/wamv/sensors/gps/gps/fix", self._on_gps, qos_profile_sensor_data)
            self.create_subscription(Imu, "/wamv/sensors/imu/imu/data", self._on_imu, qos_profile_sensor_data)
            self.create_subscription(Image, "/wamv/sensors/cameras/front_left_camera_sensor/image_raw", self._on_front_cam, 10)
            self.create_subscription(Image, "/chase_drone/image", self._on_drone_image, 10)
            self.create_subscription(Float64, "/wamv/thrusters/left/thrust", self._on_lt, 10)
            self.create_subscription(Float64, "/wamv/thrusters/right/thrust", self._on_rt, 10)
            self.create_subscription(TwistStamped, "/usv/control/survey_cmd_vel", lambda m: setattr(self, "survey_cmd", m), 10)
            self.create_subscription(TwistStamped, "/usv/control/avoid_cmd_vel", lambda m: setattr(self, "avoid_cmd", m), 10)
            self.create_subscription(MissionStatus, "/usv/mission/status", self._on_mstatus, 10)
            self.create_subscription(ObstacleArray, "/usv/safety/obstacles", self._on_obs, 10)
            self.create_subscription(BathymetricGrid, "/usv/bathymetry/grid", self._on_bathy, 10)
            self.create_subscription(String, "/usv/necklink/status_json", self._on_nl, 10)
            self.create_subscription(Odometry, "/odometry/filtered", self._on_ekf, 10)
            self.create_subscription(BatteryStatus, "/usv/system/battery", self._on_batt, 10)
            self.create_subscription(String, "/usv/power/mode", self._on_pmode, 10)
            self.create_subscription(MissionStatus, "/usv/safety/status", self._on_saf, 10)

            self.create_timer(0.1, self._tick_10hz)
            self.create_timer(0.05, self._drone_tick)

        def _record_state(self, tag: str) -> None:
            if not self.states_visited or self.states_visited[-1] != tag:
                self.states_visited.append(tag)

        def _on_clock(self, msg: Clock) -> None:
            t = msg.clock.sec + msg.clock.nanosec * 1e-9
            if self.sim_t0 is None:
                self.sim_t0 = t
            self.sim_t = t - self.sim_t0
            if (self.sim_t >= max_sim_s and self.frame_count >= 210) or (time.time() - self.wall_start) > 140.0:
                self.done = True

        def _on_imu(self, msg: Imu) -> None:
            self.msg_counts["imu"] += 1
            q = msg.orientation
            self.roll, self.pitch, self.yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
            self.wz = float(msg.angular_velocity.z)
            if scen_id == 4:
                self.ekf_imu_pub.publish(msg)
            self._pub_odom_mru()

        def _on_gps(self, msg: NavSatFix) -> None:
            if math.isnan(msg.latitude) or math.isnan(msg.longitude):
                return
            self.msg_counts["gps"] += 1
            if self.lat0 is None:
                self.lat0, self.lon0 = msg.latitude, msg.longitude
            x = spawn_enu[0] + (msg.longitude - self.lon0) * math.cos(math.radians(self.lat0)) * 111319.9
            y = spawn_enu[1] + (msg.latitude - self.lat0) * 111319.9
            if self.prev_enu is not None and self.prev_gps_t is not None:
                dt = self.sim_t - self.prev_gps_t
                if dt > 0.05:
                    self.speed_mps = 0.5 * self.speed_mps + 0.5 * (math.hypot(x - self.prev_enu[0], y - self.prev_enu[1]) / dt)
                    self.prev_enu = (x, y)
                    self.prev_gps_t = self.sim_t
            else:
                self.prev_enu = (x, y)
                self.prev_gps_t = self.sim_t
            self.enu_x, self.enu_y = x, y
            self.true_pts.append((x, y))

            if scen_id == 4:
                # Simulated 5s GPS outage (sim_t 12s..17s) while EKF coasts on DVL+IMU
                self.gps_outage_active = 12.0 <= self.sim_t <= 17.0
                if not self.gps_outage_active:
                    nx = x + float(self.rng.normal(0.0, 1.1))
                    ny = y + float(self.rng.normal(0.0, 1.1))
                    self.raw_gps_pts.append((nx, ny))
                    pmsg = PoseWithCovarianceStamped()
                    pmsg.header.stamp = self.get_clock().now().to_msg()
                    pmsg.header.frame_id = "odom"
                    pmsg.pose.pose.position.x = nx
                    pmsg.pose.pose.position.y = ny
                    pmsg.pose.pose.orientation.w = 1.0
                    pmsg.pose.covariance[0] = 1.5
                    pmsg.pose.covariance[7] = 1.5
                    self.ekf_gps_pub.publish(pmsg)

                wod = Odometry()
                wod.header.stamp = self.get_clock().now().to_msg()
                wod.header.frame_id = "odom"
                wod.child_frame_id = "base_link"
                wod.twist.twist.linear.x = float(self.speed_mps)
                wod.twist.twist.angular.z = float(self.wz)
                self.ekf_wheel_pub.publish(wod)

            self._pub_odom_mru()

        def _pub_odom_mru(self) -> None:
            od = Odometry()
            od.header.stamp = self.get_clock().now().to_msg()
            od.header.frame_id = "map"
            od.child_frame_id = "base_link"
            od.pose.pose.position.x = float(self.enu_x)
            od.pose.pose.position.y = float(self.enu_y)
            od.pose.pose.orientation.w = math.cos(0.5 * self.yaw)
            od.pose.pose.orientation.z = math.sin(0.5 * self.yaw)
            od.twist.twist.linear.x = float(self.speed_mps)
            od.twist.twist.angular.z = float(self.wz)
            self.odom_pub.publish(od)

            mru = MRUData()
            mru.header = od.header
            mru.roll, mru.pitch, mru.heading = float(self.roll), float(self.pitch), float(self.yaw)
            self.mru_pub.publish(mru)

        def _on_ekf(self, msg: Odometry) -> None:
            self.ekf_pts.append((
                spawn_enu[0] + float(msg.pose.pose.position.x),
                spawn_enu[1] + float(msg.pose.pose.position.y),
            ))

        def _on_lt(self, m: Float64) -> None:
            self.left_thrust = float(m.data)
            self.msg_counts["thrust"] += 1

        def _on_rt(self, m: Float64) -> None:
            self.right_thrust = float(m.data)

        def _on_mstatus(self, m: MissionStatus) -> None:
            self.mission_state = m.state_name or "SURVEY"
            self.wp_completed = int(m.waypoints_completed)
            if m.waypoints_total > 0:
                self.wp_total = int(m.waypoints_total)

        def _on_obs(self, m: ObstacleArray) -> None:
            self.msg_counts["lidar"] += 1
            av = [o.cpa for o in m.obstacles if o.colregs_situation == "AVOID"]
            self.avoid_active = len(av) > 0
            if av:
                self.avoid_cpa = float(min(av))

        def _on_bathy(self, m: BathymetricGrid) -> None:
            self.msg_counts["bathy"] += 1
            self.bathy_cells = int(m.valid_count)
            self.bathy_cov = float(m.coverage_percent)
            h, w = int(m.height), int(m.width)
            if h > 0 and w > 0 and len(m.depths) == h * w:
                arr = np.asarray(m.depths, dtype=np.float32).reshape((h, w))
                self.bathy_rgb = depth_to_rgb(arr)

        def _on_nl(self, m: String) -> None:
            self.msg_counts["necklink"] += 1
            try:
                self.necklink_st = json.loads(m.data)
            except Exception:
                pass

        def _on_batt(self, m: BatteryStatus) -> None:
            self.soc_pct = float(m.state_of_charge)
            self.batt_v = float(m.voltage)

        def _on_pmode(self, m: String) -> None:
            self.power_mode = m.data or "NORMAL"

        def _on_saf(self, m: MissionStatus) -> None:
            self.safety_state = m.state_name or "OK"

        def _on_front_cam(self, msg: Image) -> None:
            self.msg_counts["cam"] += 1
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
            self.front_rgb = arr
            self.horizon_info = MarineVisionEngine.estimate_horizon(arr)[:4]

        def _drone_tick(self) -> None:
            self.smooth_x = 0.90 * self.smooth_x + 0.10 * self.enu_x
            self.smooth_y = 0.90 * self.smooth_y + 0.10 * self.enu_y
            self.smooth_yaw = wrap_angle(self.smooth_yaw + 0.06 * wrap_angle(self.yaw - self.smooth_yaw))
            cx_e = self.smooth_x - 10.5 * math.cos(self.smooth_yaw) + 3.8 * math.sin(self.smooth_yaw)
            cy_e = self.smooth_y - 10.5 * math.sin(self.smooth_yaw) - 3.8 * math.cos(self.smooth_yaw)
            tx_e = self.smooth_x + 3.2 * math.cos(self.smooth_yaw)
            ty_e = self.smooth_y + 3.2 * math.sin(self.smooth_yaw)
            qx, qy, qz, qw = look_at_quat((gz_ox + cx_e, gz_oy + cy_e, 4.6), (gz_ox + tx_e, gz_oy + ty_e, 0.6))
            req = pose_pb2.Pose()
            req.name = "chase_drone"
            req.position.x, req.position.y, req.position.z = gz_ox + cx_e, gz_oy + cy_e, 4.6
            req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = qx, qy, qz, qw
            gz_node.request("/world/sydney_regatta/set_pose", req, pose_pb2.Pose, bool_pb2.Boolean, 80)

        def _pub_mbes(self, single_beam: bool = False) -> None:
            now_msg = self.get_clock().now().to_msg()
            if self.sim_t - self.last_svp_t >= 2.0:
                svp = SVPData()
                svp.header.stamp = now_msg
                svp.depth_samples = [0.0, 25.0, 50.0, 100.0]
                svp.velocity_samples = [1500.0, 1495.0, 1490.0, 1485.0]
                self.svp_pub.publish(svp)
                self.last_svp_t = self.sim_t

            if self.sim_t - self.last_mbes_t >= 0.2:
                self.last_mbes_t = self.sim_t
                num_beams = 1 if single_beam else 512
                angles = np.array([0.0]) if single_beam else np.linspace(-math.radians(60.0), math.radians(60.0), num_beams)
                approx_d = seabed_depth_m(self.enu_x, self.enu_y)
                across = approx_d * np.tan(angles)
                bx = self.enu_x - across * math.sin(self.yaw)
                by = self.enu_y + across * math.cos(self.yaw)
                depths = np.array([seabed_depth_m(float(x), float(y)) for x, y in zip(bx, by)], dtype=np.float64)
                ping = MBESPing()
                ping.header.stamp = now_msg
                ping.header.frame_id = "base_link"
                ping.num_beams = num_beams
                ping.swath_angle = math.radians(120.0)
                ping.sound_velocity = 1500.0
                ping.beam_angles = angles.tolist()
                ping.angles = angles.tolist()
                ping.ranges = (depths / np.cos(angles)).tolist()
                ping.intensities = [0.85] * num_beams
                ping.quality_flags = [1.0] * num_beams
                self.mbes_pub.publish(ping)
                self.bathy_pts += num_beams

        def _tick_10hz(self) -> None:
            if has_crossing_vessel and self.vessel_pub is not None:
                vy = 12.0 - 0.70 * self.sim_t
                self.vessel_enu = [-6.0, vy]
                tw = twist_pb2.Twist()
                tw.linear.x = 0.70 if vy > -25.0 else 0.0
                self.vessel_pub.publish(tw)

            if scen_id in (1, 2, 3) or (scen_id == 6 and self.power_mode != "CRITICAL"):
                self._pub_mbes(single_beam=(scen_id == 6 and self.power_mode == "LOW_POWER"))

            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            base_cmd = self.survey_cmd.twist if self.survey_cmd else TwistStamped().twist
            if self.survey_cmd is None:
                base_cmd.linear.x = 2.4

            if scen_id == 5 and self.avoid_active and self.avoid_cmd:
                cmd.twist = self.avoid_cmd.twist
            elif scen_id == 2:
                if self.avoid_active and self.avoid_cmd:
                    cmd.twist = self.avoid_cmd.twist
                elif self.sim_t >= 29.0:
                    cmd.twist.linear.x, cmd.twist.angular.z = 0.0, 0.12
                elif self.sim_t >= 24.5:
                    hdg_home = math.atan2(-8.0 - self.enu_y, -16.0 - self.enu_x)
                    cmd.twist.linear.x = 2.4
                    cmd.twist.angular.z = max(-0.55, min(0.55, 1.1 * wrap_angle(hdg_home - self.yaw)))
                else:
                    cmd.twist = base_cmd
            elif scen_id == 6:
                if self.power_mode == "ECONOMY":
                    cmd.twist.linear.x = min(base_cmd.linear.x, 1.8)
                    cmd.twist.angular.z = base_cmd.angular.z
                elif self.power_mode == "LOW_POWER":
                    cmd.twist.linear.x = min(base_cmd.linear.x, 1.2)
                    cmd.twist.angular.z = base_cmd.angular.z
                elif self.power_mode == "CRITICAL":
                    # Abort survey -> steer straight back to home (-30, -18)
                    hdg_home = math.atan2(spawn_enu[1] - self.enu_y, spawn_enu[0] - self.enu_x)
                    err = wrap_angle(hdg_home - self.yaw)
                    cmd.twist.linear.x = 1.6
                    cmd.twist.angular.z = max(-0.55, min(0.55, 1.1 * err))
                else:
                    cmd.twist = base_cmd
            elif scen_id == 7:
                # Scenario 7 link schedule + real pynltp RS(12,8) Cauchy FEC
                if self.sim_t < 9.0:
                    self.link_state = "GOOD"
                    drop_p = 0.0
                    cmd.twist = base_cmd
                elif self.sim_t < 18.0:
                    self.link_state = "POOR"
                    drop_p = 0.20
                    cmd.twist.linear.x = min(base_cmd.linear.x, 2.0)
                    cmd.twist.angular.z = base_cmd.angular.z
                elif self.sim_t < 24.0:
                    self.link_state = "LOST"
                    drop_p = 1.0
                    self.comms_buffer.append(self.sim_t)
                    hdg_home = math.atan2(spawn_enu[1] - self.enu_y, spawn_enu[0] - self.enu_x)
                    cmd.twist.linear.x = 1.8
                    cmd.twist.angular.z = max(-0.55, min(0.55, 1.1 * wrap_angle(hdg_home - self.yaw)))
                else:
                    self.link_state = "RECONNECT"
                    drop_p = 0.0
                    self.comms_buffer = self.comms_buffer[:-4]
                    cmd.twist = base_cmd

                if nltp_codec is not None and (self.sim_t - self.last_fec_t) >= 0.8:
                    self.last_fec_t = self.sim_t
                    block = np.tile([0.2, self.speed_mps, self.yaw, self.bathy_cov], (8, 1))
                    if drop_p < 0.9:
                        dropped = self.rng.random(12) < drop_p
                        rx, _, tx_pkts = nltp_codec.run_stream(block, dropped)
                        self.nltp_sent += int(tx_pkts)
                        if int(np.sum(~dropped)) >= 8:
                            self.nltp_rec += int(tx_pkts)
                        else:
                            err = np.max(np.abs(rx - block), axis=1)
                            self.nltp_rec += int(round(tx_pkts * (np.sum(err < 1.0) / 8.0)))
                        self.nltp_rx_pct = 100.0 * self.nltp_rec / max(1, self.nltp_sent)
            elif scen_id == 8:
                # Scenario 8 real fault injections across OK, WARNING, ERROR, CRITICAL (E1/E2/E3)
                fs = FrontseatState(connected=True, armed=True, mode="GUIDED")
                if self.sim_t < 7.0:
                    self.safety_state, self.emergency_branch = "OK", "NONE"
                    arb = self.arbitrator.arbitrate(fs, base_cmd.linear.x, base_cmd.angular.z, 0.05, 1.0, False, 85.0)
                    cmd.twist.linear.x, cmd.twist.angular.z = arb.linear_x, arb.angular_z
                elif self.sim_t < 11.0:
                    self.safety_state, self.emergency_branch = "WARNING", "NONE"
                    arb = self.arbitrator.arbitrate(fs, base_cmd.linear.x, base_cmd.angular.z, 0.05, 1.0, False, 35.0)
                    cmd.twist.linear.x, cmd.twist.angular.z = arb.linear_x, arb.angular_z
                elif self.sim_t < 15.0:
                    self.safety_state, self.emergency_branch = "ERROR", "DEGRADED"
                    arb = self.arbitrator.arbitrate(fs, base_cmd.linear.x * 0.5, base_cmd.angular.z, 0.05, 1.0, False, 25.0)
                    cmd.twist.linear.x, cmd.twist.angular.z = arb.linear_x, arb.angular_z
                elif self.sim_t < 20.0:
                    self.safety_state, self.emergency_branch = "CRITICAL", "E1_ESTOP"
                    self.estop_pub.publish(Bool(data=True))
                    arb = self.arbitrator.arbitrate(fs, base_cmd.linear.x, base_cmd.angular.z, 0.05, 1.0, True, 25.0)
                    cmd.twist.linear.x, cmd.twist.angular.z = arb.linear_x, arb.angular_z
                elif self.sim_t < 25.0:
                    self.safety_state, self.emergency_branch = "CRITICAL", "E2_RTB"
                    self.estop_pub.publish(Bool(data=False))
                    _ = self.arbitrator.arbitrate(fs, base_cmd.linear.x, base_cmd.angular.z, 0.05, 3605.0, False, 12.0)
                    hdg_home = math.atan2(spawn_enu[1] - self.enu_y, spawn_enu[0] - self.enu_x)
                    cmd.twist.linear.x = 1.6
                    cmd.twist.angular.z = max(-0.55, min(0.55, 1.1 * wrap_angle(hdg_home - self.yaw)))
                else:
                    self.safety_state, self.emergency_branch = "CRITICAL", "E3_STATION_KEEP"
                    cmd.twist.linear.x, cmd.twist.angular.z = 0.0, 0.15
            else:
                cmd.twist = base_cmd

            self.cmd_pub.publish(cmd)

        def _active_flowchart_state(self) -> Tuple[List[str], List[Tuple[str, str]], str]:
            t = self.sim_t
            if scen_id == 1:
                phase = int(t / 2.5) % 4
                if phase == 0:
                    self._record_state("TIER1_SENSORS")
                    return ["shore", "comms", "sensors", "tier1"], [("shore", "comms"), ("comms", "tier1"), ("sensors", "tier1")], "TIER 1 + SENSORS"
                if phase == 1:
                    self._record_state("TIER2_ROS2")
                    return ["sensors", "tier2", "tier1"], [("sensors", "tier2"), ("tier2", "tier1")], "TIER 2 ROS 2"
                if phase == 2:
                    self._record_state("TIER3_AI_CUDA")
                    return ["vision", "cuda", "tier2"], [("vision", "tier2"), ("cuda", "tier2")], "TIER 3 VISION + CUDA"
                self._record_state("ACTUATION_PEMS")
                return ["tier1", "estop", "pems", "pods"], [("tier1", "estop"), ("estop", "pods"), ("pems", "pods")], "POD ACTUATION"

            if scen_id == 2:
                if t < 2.5:
                    self._record_state("START_CHECK")
                    return ["start", "check", "transit"], [("start", "check"), ("check", "transit")], "PRE-ARM OK -> TRANSIT"
                if self.avoid_active:
                    self._record_state("OBSTACLE_AVOID")
                    return ["survey", "obs", "avoid"], [("survey", "obs"), ("obs", "avoid"), ("avoid", "survey")], "COLREGs AVOID"
                if 19.0 <= t < 24.5:
                    self._record_state("INFILL_RESURVEY")
                    return ["survey", "cov", "infill"], [("survey", "cov"), ("cov", "infill"), ("infill", "survey")], "COV <90% -> INFILL"
                if t >= 29.0:
                    self._record_state("STATION_KEEP_END")
                    return ["rtb", "sk", "end"], [("rtb", "sk"), ("sk", "end")], "STATION KEEP -> END"
                if t >= 24.5 or self.mission_state == "RTB":
                    self._record_state("RETURN_TO_BASE")
                    return ["cov", "rtb"], [("cov", "rtb")], "COV >90% -> RTB"
                self._record_state("SURVEY_MODE")
                return ["survey"], [("transit", "survey")], "SURVEY MODE"

            if scen_id == 3:
                step = int(t / 1.5) % 6
                if step == 0:
                    self._record_state("BEAM_FORMING")
                    return ["mbes", "bf"], [("mbes", "bf")], "CUDA BEAM FORMING"
                if step == 1:
                    self._record_state("MOTION_COMP")
                    return ["mru", "mc"], [("bf", "mc"), ("mru", "mc")], "CUDA MOTION COMP"
                if step == 2:
                    self._record_state("SVP_RAY_TRACE")
                    return ["svp", "ray"], [("mc", "ray"), ("svp", "ray")], "CUDA SVP RAY TRACE"
                if step == 3:
                    self._record_state("GEOREFERENCE")
                    return ["geo", "out"], [("ray", "geo"), ("geo", "out")], "YAW GEOREF + FILTER"
                if step == 4:
                    self._record_state("CUBE_GRID")
                    return ["cube", "qc"], [("out", "cube"), ("cube", "qc")], "CUDA CUBE GRID"
                self._record_state("QC_OK")
                return ["qc", "cont"], [("qc", "cont")], "QC OK (SURVEY)"

            if scen_id == 4:
                if self.gps_outage_active:
                    self._record_state("GPS_OUTAGE_DEAD_RECKON")
                    return ["imu", "dvl", "comp", "ekf", "out"], [("imu", "tf"), ("dvl", "tf"), ("tf", "ekf"), ("ekf", "out")], "GPS OUTAGE -> IMU+DVL"
                self._record_state("EKF_FUSION_LOCK")
                return ["gps", "imu", "dvl", "tf", "ekf", "out", "nav", "bathy"], [("gps", "tf"), ("imu", "tf"), ("dvl", "tf"), ("tf", "ekf"), ("ekf", "out"), ("out", "nav"), ("out", "bathy")], "15D EKF FUSED LOCK"

            if scen_id == 5:
                if self.avoid_active:
                    self._record_state("HIGH_COLREGS_AVOID")
                    return ["lidar", "cam", "fuse", "cpa", "risk", "high", "avoid"], [("lidar", "fuse"), ("cam", "fuse"), ("fuse", "cpa"), ("cpa", "risk"), ("risk", "high"), ("high", "avoid")], f"HIGH COLREGs (CPA {self.avoid_cpa:.1f}m)"
                if t > 24.0:
                    self._record_state("RETURN_TO_SURVEY")
                    return ["low", "ret"], [("low", "ret")], "THREAT CLEAR -> SURVEY"
                self._record_state("LOW_MONITOR")
                return ["lidar", "cam", "ais", "fuse", "cpa", "risk", "low"], [("lidar", "fuse"), ("cam", "fuse"), ("ais", "fuse"), ("fuse", "cpa"), ("cpa", "risk"), ("risk", "low")], "LOW (MONITOR)"

            if scen_id == 6:
                self._record_state(self.power_mode)
                if self.power_mode == "NORMAL":
                    return ["batt", "pems", "check", "norm"], [("batt", "pems"), ("pems", "check"), ("check", "norm")], "NORMAL (>60%)"
                if self.power_mode == "ECONOMY":
                    return ["batt", "pems", "check", "econ"], [("batt", "pems"), ("pems", "check"), ("check", "econ")], "ECONOMY (40-60%)"
                if self.power_mode == "LOW_POWER":
                    return ["batt", "pems", "check", "lowp"], [("batt", "pems"), ("pems", "check"), ("check", "lowp")], "LOW_POWER (SBES ONLY)"
                return ["batt", "pems", "check", "crit", "rtb"], [("batt", "pems"), ("pems", "check"), ("check", "crit"), ("crit", "rtb")], "CRITICAL -> RTB ABORT"

            if scen_id == 7:
                self._record_state(self.link_state)
                if self.link_state == "GOOD":
                    return ["mgr", "nltp", "health", "good"], [("mgr", "nltp"), ("nltp", "health"), ("health", "good")], "GOOD (PRIMARY RF)"
                if self.link_state == "POOR":
                    return ["mgr", "nltp", "health", "poor"], [("mgr", "nltp"), ("nltp", "health"), ("health", "poor")], f"POOR 4G (FEC {self.nltp_rx_pct:.1f}%)"
                if self.link_state == "LOST":
                    return ["health", "lost", "rtb"], [("health", "lost"), ("lost", "rtb")], f"LOST (BUF={len(self.comms_buffer)} -> RTB)"
                return ["lost", "flush"], [("lost", "flush")], "RECONNECT -> FLUSH"

            # Scenario 8
            self._record_state(f"{self.safety_state}_{self.emergency_branch}")
            if self.safety_state == "OK":
                return ["mon", "eval", "ok"], [("mon", "eval"), ("eval", "ok")], "OK (NORMAL)"
            if self.safety_state == "WARNING":
                return ["mon", "eval", "warn"], [("mon", "eval"), ("eval", "warn")], "WARNING (ALERT)"
            if self.safety_state == "ERROR":
                return ["mon", "eval", "err"], [("mon", "eval"), ("eval", "err")], "ERROR (DEGRADED 50%)"
            if self.emergency_branch == "E1_ESTOP":
                return ["eval", "crit", "arb", "e1"], [("eval", "crit"), ("crit", "arb"), ("arb", "e1")], "CRITICAL -> E-STOP (0 N)"
            if self.emergency_branch == "E2_RTB":
                return ["eval", "crit", "arb", "e2"], [("eval", "crit"), ("crit", "arb"), ("arb", "e2")], "CRITICAL -> RTL HOME"
            return ["eval", "crit", "arb", "e3"], [("eval", "crit"), ("crit", "arb"), ("arb", "e3")], "CRITICAL -> STATION KEEP"

        def _draw_scenario_pip(self, canvas: PILImage.Image, d: ImageDraw.ImageDraw) -> None:
            # Top-Left Front Cam where useful (Scenarios 1, 2, 5)
            if scen_id in (1, 2, 5) and self.front_rgb is not None:
                pw, ph = 236, 134
                cam = PILImage.fromarray(self.front_rgb, mode="RGB").resize((pw, ph))
                if self.horizon_info is not None:
                    cd = ImageDraw.Draw(cam)
                    sl, ic, rdeg, _ = self.horizon_info
                    sy = ph / self.front_rgb.shape[0]
                    cd.line([(0, int(ic * sy)), (pw, int((sl * (self.front_rgb.shape[1] - 1) + ic) * sy))], fill=(250, 204, 21), width=2)
                    cd.text((5, 4), f"VISION Roll {rdeg:+.1f}d", fill=(250, 204, 21), font=fonts["edge"])
                canvas.paste(cam, (12, 12))
                d.rectangle([10, 10, 12 + pw + 2, 12 + ph + 2], outline=(56, 189, 248, 230), width=2)

            # Top-Right 3D-Pane PiP (x=545..788, y=12..182)
            px0, py0, pw, ph = 542, 12, 246, 174
            d.rectangle([px0, py0, px0 + pw, py0 + ph], fill=(10, 18, 34, 225), outline=(56, 189, 248, 235), width=2)
            if scen_id == 1:
                elapsed_s = max(0.5, self.sim_t)
                d.text((px0 + 8, py0 + 6), "LIVE ROS 2 TOPIC RATES (Hz)", fill=(56, 189, 248, 255), font=fonts["hud_b"])
                rates = [
                    f"GPS-RTK:  {self.msg_counts['gps']/elapsed_s:5.1f} Hz",
                    f"IMU/MRU:  {self.msg_counts['imu']/elapsed_s:5.1f} Hz",
                    f"2D LiDAR: {self.msg_counts['lidar']/elapsed_s:5.1f} Hz",
                    f"CUDA Grid:{self.msg_counts['bathy']/elapsed_s:5.1f} Hz",
                    f"NeckLink: {self.msg_counts['necklink']/elapsed_s:5.1f} Hz",
                    f"Thrusters:{self.msg_counts['thrust']/elapsed_s:5.1f} Hz",
                ]
                for idx, line in enumerate(rates):
                    d.text((px0 + 10, py0 + 28 + idx * 22), line, fill=(226, 232, 240, 255), font=fonts["hud"])
            elif scen_id in (2, 3):
                hdr_txt = f"CUDA BATHY ({self.bathy_cov:.1f}% cov)" if scen_id == 2 else f"CUDA 512-BEAM ({self.bathy_cov:.1f}% cov)"
                d.text((px0 + 8, py0 + 6), hdr_txt, fill=(186, 230, 253, 255), font=fonts["hud_b"])
                if self.bathy_rgb is not None:
                    hm = PILImage.fromarray(np.flipud(self.bathy_rgb), mode="RGB").resize((pw - 16, ph - 32), resample=PILImage.NEAREST)
                    canvas.paste(hm, (px0 + 8, py0 + 24))
            elif scen_id == 4:
                tag = "GPS OUTAGE (COASTING)" if self.gps_outage_active else "EKF vs NOISY GPS"
                d.text((px0 + 8, py0 + 6), tag, fill=(250, 204, 21, 255) if self.gps_outage_active else (74, 222, 128, 255), font=fonts["hud_b"])
                for gx, gy in self.raw_gps_pts[-45:]:
                    sx = px0 + 12 + int(((gx + 40.0) / 80.0) * (pw - 24))
                    sy = py0 + ph - 12 - int(((gy + 30.0) / 60.0) * (ph - 36))
                    if px0 + 6 <= sx <= px0 + pw - 6 and py0 + 24 <= sy <= py0 + ph - 6:
                        d.ellipse([sx - 2, sy - 2, sx + 2, sy + 2], fill=(248, 113, 113, 210))
                if len(self.ekf_pts) >= 2:
                    epts = [
                        (max(px0 + 6, min(px0 + pw - 6, px0 + 12 + int(((ex + 40.0) / 80.0) * (pw - 24)))),
                         max(py0 + 24, min(py0 + ph - 6, py0 + ph - 12 - int(((ey + 30.0) / 60.0) * (ph - 36)))))
                        for ex, ey in self.ekf_pts[-120:]
                    ]
                    d.line(epts, fill=(56, 189, 248, 255), width=2)
            elif scen_id == 5:
                d.text((px0 + 8, py0 + 6), "COLREGs RADAR + NECKLINK", fill=(251, 146, 60, 255), font=fonts["hud_b"])
                cx, cy = px0 + pw // 2, py0 + ph // 2 + 10
                for r in (26, 52):
                    d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=(51, 65, 85, 220), width=1)
                d.polygon([(cx, cy - 7), (cx + 5, cy + 5), (cx - 5, cy + 5)], fill=(250, 204, 21, 255))
                for ox, oy in buoys_enu + ([tuple(self.vessel_enu)] if has_crossing_vessel else []):
                    rel = wrap_angle(math.atan2(oy - self.enu_y, ox - self.enu_x) - self.yaw)
                    dist = math.hypot(ox - self.enu_x, oy - self.enu_y)
                    rr = min(56, dist * 1.4)
                    px = cx + int(-rr * math.sin(rel))
                    py = cy + int(-rr * math.cos(rel))
                    d.ellipse([px - 4, py - 4, px + 4, py + 4], fill=(239, 68, 68, 255))
                d.text((px0 + 8, py0 + ph - 20), f"CNS: {self.necklink_st.get('mode','INIT')} 0x{self.necklink_st.get('cervical_wire_hex','')}", fill=(167, 243, 208, 255), font=fonts["edge"])
            elif scen_id == 6:
                d.text((px0 + 8, py0 + 6), f"PEMS: {self.power_mode}", fill=(250, 204, 21, 255), font=fonts["hud_b"])
                d.text((px0 + 8, py0 + 30), f"SOC: {self.soc_pct:5.1f}%   Bus: {self.batt_v:4.1f}V", fill=(241, 245, 249, 255), font=fonts["hud"])
                d.rectangle([px0 + 12, py0 + 54, px0 + pw - 12, py0 + 78], outline=(148, 163, 184, 220), width=2)
                fill_w = int((pw - 28) * max(0.0, min(1.0, self.soc_pct / 100.0)))
                bcol = (34, 197, 94, 255) if self.soc_pct > 60 else ((56, 189, 248, 255) if self.soc_pct > 40 else ((245, 158, 11, 255) if self.soc_pct > 20 else (239, 68, 68, 255)))
                d.rectangle([px0 + 14, py0 + 56, px0 + 14 + fill_w, py0 + 76], fill=bcol)
                sonar_str = "SONAR: MBES 512-BEAM ON" if self.power_mode in ("NORMAL", "ECONOMY") else ("SONAR: SBES 1-BEAM ONLY" if self.power_mode == "LOW_POWER" else "SONAR: SHED -> RTB")
                d.text((px0 + 8, py0 + 96), sonar_str, fill=(186, 230, 253, 255), font=fonts["hud"])
            elif scen_id == 7:
                d.text((px0 + 8, py0 + 6), f"LINK: {self.link_state}", fill=(45, 212, 191, 255), font=fonts["hud_b"])
                d.text((px0 + 8, py0 + 32), f"pynltp RS(12,8): {self.nltp_rx_pct:5.1f}% RX", fill=(241, 245, 249, 255), font=fonts["hud"])
                d.text((px0 + 8, py0 + 54), f"Pkts Rec: {self.nltp_rec}/{self.nltp_sent}", fill=(167, 243, 208, 255), font=fonts["hud"])
                d.text((px0 + 8, py0 + 76), f"Buffered Msgs: {len(self.comms_buffer)}", fill=(251, 146, 60, 255), font=fonts["hud"])
            elif scen_id == 8:
                d.text((px0 + 8, py0 + 6), f"SAFETY: {self.safety_state}", fill=(239, 68, 68, 255) if self.safety_state == "CRITICAL" else (74, 222, 128, 255), font=fonts["hud_b"])
                d.text((px0 + 8, py0 + 32), f"Branch: {self.emergency_branch}", fill=(250, 204, 21, 255), font=fonts["hud"])
                d.text((px0 + 8, py0 + 54), f"Thrusters: L={self.left_thrust:.0f}N R={self.right_thrust:.0f}N", fill=(241, 245, 249, 255), font=fonts["hud"])

        def _on_drone_image(self, msg: Image) -> None:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
            cam_pil = PILImage.fromarray(arr, mode="RGB")
            if cam_pil.size != (800, 630):
                cam_pil = cam_pil.resize((800, 630))

            active_nodes, active_edges, badge = self._active_flowchart_state()
            fc_pil = render_flowchart_pane(diagram, active_nodes, active_edges, self.sim_t, fonts)

            frame = PILImage.new("RGBA", (1280, 720), (10, 18, 32, 255))
            frame.paste(cam_pil, (0, 0))
            frame.paste(fc_pil, (800, 0))

            ov = PILImage.new("RGBA", (1280, 720), (0, 0, 0, 0))
            d = ImageDraw.Draw(ov)
            self._draw_scenario_pip(frame, d)

            # Bottom 90px HUD bar
            d.rectangle([0, 630, 1280, 720], fill=(10, 18, 32, 245))
            d.line([(0, 630), (1280, 630)], fill=(56, 189, 248, 235), width=2)
            d.text((16, 638), f"AHSC USV  |  {diagram.title}", fill=(224, 242, 254, 255), font=fonts["hdr"])
            d.rounded_rectangle([520, 636, 785, 659], radius=4, fill=(30, 64, 175, 240))
            d.text((530, 641), badge[:32], fill=(255, 255, 255, 255), font=fonts["hud_b"])

            hdg_deg = (90.0 - math.degrees(self.yaw)) % 360.0
            r1 = f"Sim: {self.sim_t:5.1f}s   Speed: {self.speed_mps:4.2f} m/s ({self.speed_mps*1.94384:4.1f} kt)   Hdg: {hdg_deg:5.1f} deg   ENU: ({self.enu_x:5.1f}, {self.enu_y:5.1f}) m   Thrust L/R: {self.left_thrust:5.0f}/{self.right_thrust:5.0f} N"
            r2 = f"WP: {self.wp_completed}/{self.wp_total}   Bathy: {self.bathy_cov:4.1f}% ({self.bathy_cells} cells)   SOC: {self.soc_pct:4.1f}% ({self.power_mode})   Link: {self.link_state} ({self.nltp_rx_pct:4.1f}% FEC)   Safety: {self.safety_state}"
            d.text((16, 668), r1, fill=(241, 245, 249, 255), font=fonts["hud"])
            d.text((16, 690), r2, fill=(148, 163, 184, 255), font=fonts["hud"])

            comp = PILImage.alpha_composite(frame, ov).convert("RGB")
            self.frame_count += 1
            comp.save(frames_dir / f"frame_{self.frame_count:05d}.jpg", quality=90)
            self.last_frame_pil = comp

            if not self.kf_saved and self.sim_t >= kf_times[scen_id]:
                comp.save(out_dir / f"fc{scen_id:02d}_keyframe.png")
                self.kf_saved = True

    rclpy.init()
    node = FlowchartOrchestrator()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.015)
    finally:
        if not node.kf_saved and node.last_frame_pil is not None:
            node.last_frame_pil.save(out_dir / f"fc{scen_id:02d}_keyframe.png")
        wall_elapsed = time.time() - node.wall_start
        metrics = {
            "scenario_id": scen_id,
            "slug": diagram.slug,
            "frame_count": node.frame_count,
            "sim_elapsed_sec": round(node.sim_t, 3),
            "wall_elapsed_sec": round(wall_elapsed, 3),
            "states_visited": node.states_visited,
            "bathy_points": node.bathy_pts,
            "bathy_valid_cells": node.bathy_cells,
            "bathy_coverage_pct": round(node.bathy_cov, 3),
            "soc_final_pct": round(node.soc_pct, 2),
            "power_mode_final": node.power_mode,
            "nltp_sent": node.nltp_sent,
            "nltp_recovered": node.nltp_rec,
            "nltp_rx_pct": round(node.nltp_rx_pct, 2),
            "msg_counts": node.msg_counts,
        }
        node.destroy_node()
        rclpy.shutdown()

        for p in procs:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
            except Exception:
                pass
        time.sleep(1.0)
        for lf in open_logs:
            try:
                lf.close()
            except Exception:
                pass
        cleanup_processes()

    mp4_path = out_dir / f"{diagram.slug}.mp4"
    mp4_bytes = 0
    for crf in ("24", "27", "30"):
        ff = subprocess.run(
            [
                "ffmpeg", "-y", "-framerate", "20",
                "-i", str(frames_dir / "frame_%05d.jpg"),
                "-c:v", "libx264", "-preset", "fast", "-pix_fmt", "yuv420p",
                "-crf", crf, "-movflags", "+faststart", str(mp4_path),
            ],
            text=True,
            capture_output=True,
        )
        mp4_bytes = mp4_path.stat().st_size if mp4_path.exists() else 0
        if ff.returncode == 0 and 0 < mp4_bytes < 5_000_000:
            break
    metrics["mp4_path"] = str(mp4_path)
    metrics["mp4_bytes"] = mp4_bytes
    shutil.rmtree(frames_dir, ignore_errors=True)
    return metrics


def stitch_master_reel(diagrams: Dict[int, FCDiagram], out_dir: Path, fonts: Dict[str, Any]) -> Dict[str, Any]:
    """Concatenate all 8 flowchart MP4s with 2.5 s chapter title slates."""
    slate_dir = out_dir / "_slates"
    slate_dir.mkdir(parents=True, exist_ok=True)
    concat_txt = out_dir / "_concat.txt"
    lines: List[str] = []

    for sid in range(1, 9):
        diag = diagrams[sid]
        clip = out_dir / f"{diag.slug}.mp4"
        if not clip.exists():
            return {"master_created": False, "missing": str(clip)}

        slate_png = slate_dir / f"slate_{sid:02d}.png"
        slate_mp4 = slate_dir / f"slate_{sid:02d}.mp4"
        im = PILImage.new("RGB", (1280, 720), (10, 18, 34))
        d = ImageDraw.Draw(im)
        d.rectangle([48, 48, 1232, 672], outline=(56, 189, 248), width=3)
        d.text((88, 190), "AHSC AUTONOMOUS USV  |  VRX SIMULATION SUITE", fill=(56, 189, 248), font=fonts["hdr"])
        d.text((88, 255), diag.title, fill=(248, 250, 252), font=fonts["title"])
        d.text((88, 320), diag.subtitle, fill=(148, 163, 184), font=fonts["subtitle"])
        d.text((88, 560), "ROS 2 Jazzy  |  Gazebo Harmonic  |  CUDA Bathymetry  |  NeckLink CNS + pynltp FEC", fill=(100, 116, 139), font=fonts["hud"])
        im.save(slate_png)

        subprocess.run(
            [
                "ffmpeg", "-y", "-loop", "1", "-t", "2.5", "-i", str(slate_png),
                "-r", "20", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24",
                str(slate_mp4),
            ],
            check=True,
            capture_output=True,
        )
        lines.append(f"file '{slate_mp4}'")
        lines.append(f"file '{clip}'")

    concat_txt.write_text("\n".join(lines) + "\n", encoding="utf-8")
    master_mp4 = out_dir / "00_ahsc_all_8_flowcharts_master.mp4"
    master_bytes = 0
    for crf in ("24", "26", "28", "30"):
        subprocess.run(
            [
                "ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", str(concat_txt),
                "-c:v", "libx264", "-preset", "fast", "-pix_fmt", "yuv420p",
                "-crf", crf, "-movflags", "+faststart", str(master_mp4),
            ],
            check=True,
            capture_output=True,
        )
        master_bytes = master_mp4.stat().st_size
        if master_bytes < 32_000_000:
            break

    shutil.rmtree(slate_dir, ignore_errors=True)
    concat_txt.unlink(missing_ok=True)
    return {"master_created": True, "master_path": str(master_mp4), "master_bytes": master_bytes}


def main() -> None:
    parser = argparse.ArgumentParser(description="Record 8-Flowchart Real VRX Simulation Videos")
    parser.add_argument("--scenarios", type=str, default="1,2,3,4,5,6,7,8", help="Comma-separated scenario IDs 1..8")
    parser.add_argument("--out-dir", type=str, default="/content/flowchart_videos")
    parser.add_argument("--no-master", action="store_true", help="Skip master reel stitching")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    diagrams = build_8_diagrams()
    fonts = load_fonts()
    launch_path = ensure_vrx_custom_launch()

    selected = [int(x.strip()) for x in args.scenarios.split(",") if x.strip()]
    report_path = out_dir / "flowcharts_report.json"
    existing: Dict[str, Any] = {}
    if report_path.exists():
        try:
            existing = json.loads(report_path.read_text(encoding="utf-8"))
        except Exception:
            existing = {}
    scenarios_out: Dict[str, Any] = existing.get("scenarios", {})

    for sid in selected:
        if sid not in diagrams:
            raise ValueError(f"Unknown scenario id: {sid}")
        print(f"=== Running Flowchart Scenario {sid}: {diagrams[sid].slug} ===", flush=True)
        res = run_single_scenario(sid, diagrams[sid], out_dir, launch_path, fonts)
        scenarios_out[str(sid)] = res
        print(json.dumps(res, indent=2), flush=True)

    master_info = {}
    if not args.no_master and all((out_dir / f"{diagrams[s].slug}.mp4").exists() for s in range(1, 9)):
        master_info = stitch_master_reel(diagrams, out_dir, fonts)

    full_report = {"scenarios": scenarios_out, "master": master_info}
    report_path.write_text(json.dumps(full_report, indent=2), encoding="utf-8")
    print("FLOWCHARTS_COMPLETE:", json.dumps(full_report, indent=2), flush=True)


if __name__ == "__main__":
    main()
