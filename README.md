# AHSC Autonomy — Unified Autonomous Hydrographic Survey Craft Stack

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![ArduPilot Rover/Boat](https://img.shields.io/badge/Autopilot-ArduPilot%20Rover%2FBoat-1E88E5)](https://ardupilot.org/rover/)
[![Virtual RobotX (VRX)](https://img.shields.io/badge/Sim-Gazebo%20%7C%20VRX-FF6F00)](https://robotx.org/)
[![YOLOv11m Marine Vision](https://img.shields.io/badge/Perception-YOLOv11m%20%2B%20COLREGs-10B981)](perception/README.md)
[![CUDA Bathymetry](https://img.shields.io/badge/Bathymetry-CUDA%20CUBE%20QC-76B900)](ros2_ws/src/usv_bathymetry)
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Amandeep-Tridel/ahsc-autonomy/blob/main/notebooks/AHSC_VRX_Colab_Build_and_SITL.ipynb)
[![CI](https://github.com/Amandeep-Tridel/ahsc-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/Amandeep-Tridel/ahsc-autonomy/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Unified autonomy, navigation, marine perception, simulation, and systems-engineering repository for an **Autonomous Hydrographic Survey Craft (AHSC)** — a `< 6 m` series-hybrid catamaran with twin rim-drive electric pods engineered for IHO S-44 nearshore and harbour bathymetric surveying.

---

## Architecture Overview: Frontseat–Backseat Split

Synthesized from commercial hydrographic USVs (**GEOxyz GeoDrone 6800**: `ArduPilot + ROS`, HYPACK/QINSy/QGC) and international maritime autonomy benchmarks (**Maritime RobotX / Virtual RobotX (VRX)** & **NUS Bumblebee**), the stack enforces strict separation between deterministic marine safety and high-level AI/survey intelligence:

```mermaid
graph LR
    OCS["Shore Operator Station<br/>QGC / Mission Planner<br/>HYPACK / QINSy + Video HUD"] <-->|"LOS RF >= 6 km<br/>+ 4G/LTE Backup"| COMMS["Onboard C3"]
    RC["Manual RC &<br/>Independent RF E-Stop"] -->|"Hardwired Cutoff"| HW["Layer 0: Safety Contactor"]

    subgraph Backseat["Layer 2 & 3 — Backseat (ROS 2 Jazzy on Jetson Orin)"]
        LOC["15-DOF EKF<br/>GNSS + IMU + DVL"]
        PERC["YOLOv11m Marine Vision<br/>+ LiDAR + AIS Fusion"]
        COL["COLREGs Avoidance<br/>& Survey Controller"]
        BATHY["CUDA MBES Pipeline<br/>Beamform + SVP + CUBE QC"]
        BRIDGE["usv_ardupilot_bridge<br/>Safety Arbitrator (20 Hz)"]
        LOC --> COL
        PERC --> COL
        BATHY --> COL
        COL --> BRIDGE
    end

    subgraph Frontseat["Layer 1 — Frontseat (ArduPilot Rover/Boat on Cube/Pixhawk)"]
        ARDU["ArduPilot Rover/Boat<br/>Differential Pod Mixing<br/>Geofence | Watchdog | Auto RTL"]
    end

    COMMS <--> Backseat
    COMMS <--> Frontseat
    BRIDGE <-->|"MAVLink2 / MAVROS2"| ARDU
    ARDU --> HW
    HW --> PODS["Twin Rim-Drive Electric Pods<br/>+ Series-Hybrid PEMS/Genset"]
```

- **Layer 0 (Hardware Safety):** Independent RF E-stop receiver + hardwired safety contactor cutting thruster power regardless of software state.
- **Layer 1 (Frontseat — `autopilot/` & `usv_ardupilot_bridge`):** **ArduPilot Rover/Boat** handles differential twin-pod mixing (`ThrottleLeft`/`ThrottleRight`), manual RC override, polygon geofencing, critical battery RTL, and mandatory `> 1 hr` lost-comms Return-to-Base even if the Backseat computer crashes.
- **Layer 2 (Backseat — `ros2_ws/`):** **ROS 2 Jazzy** runs 15-DOF EKF localization, Fossen LOS lawnmower survey execution + RTB, CPA/TCPA COLREGs collision avoidance, hybrid PEMS/fault supervision, **Virtual RobotX (VRX)** marine wave/wind integration, and the **NeckLink CNS + `pynltp`** reflex/FEC telemetry bridge.
- **Layer 3 (Perception & CUDA — `perception/` & `usv_bathymetry`):** Trained **YOLOv11m** marine vision models (buoys, COLREGs vessels, SAR/floating targets, optical sea-sky horizon & bearing HUD) + **CUDA** real-time multibeam beamforming, motion compensation, SVP ray tracing, and CUBE gridding.

---

## Repository Structure

| Directory | Contents | Highlights |
|---|---|---|
| [`docs/architecture/`](docs/architecture/) | Unified system diagrams, benchmark analysis & survey-aware design | 8 Mermaid diagrams ([`SYSTEM_ARCHITECTURE.md`](docs/architecture/SYSTEM_ARCHITECTURE.md)), [`BENCHMARK_STUDIES.md`](docs/architecture/BENCHMARK_STUDIES.md) (ArduPilot, GeoDrone 6800, RobotX/VRX, NUS Bumblebee), [`SURVEY_AWARE_INTELLIGENCE.md`](docs/architecture/SURVEY_AWARE_INTELLIGENCE.md) |
| [`docs/videos/`](docs/videos/) | Recorded **VRX Gazebo Harmonic** sea-trial & 8-flowchart simulation videos | Complete 3-leg + crossing-vessel + RTB sea trial (`usv_seatrial_complete.mp4`), master 8-flowchart compilation reel, 8 individual flowchart MP4s + JSON telemetry reports |
| [`docs/milestone-1/`](docs/milestone-1/) | Formal Milestone 1 engineering baseline documents | [`PDD_Rev1_Autonomy_Navigation_Comms.md`](docs/milestone-1/PDD_Rev1_Autonomy_Navigation_Comms.md), [`ICD_Rev1_Subsystem_Interfaces.md`](docs/milestone-1/ICD_Rev1_Subsystem_Interfaces.md), [`REQUIREMENTS_TRACEABILITY_MATRIX.md`](docs/milestone-1/REQUIREMENTS_TRACEABILITY_MATRIX.md) |
| [`ros2_ws/`](ros2_ws/) | **11 ROS 2 Jazzy packages** (Autonomy + ArduPilot + VRX + CUDA) | `usv_ardupilot_bridge`, `usv_vrx_integration` (VRX + NeckLink), `usv_navigation`, `usv_control`, `usv_obstacle`, `usv_safety`, `usv_bathymetry` (CUDA), `usv_sensors`, `usv_description`, `usv_gazebo`, `usv_msgs` |
| [`autopilot/`](autopilot/) | Frontseat **ArduPilot Rover/Boat** params, SITL & safety tools | Twin rim-drive catamaran `.param` baseline, VRX SITL overlay, SITL launcher, offline & live MAVLink safety auditor |
| [`perception/`](perception/) | **YOLOv11m** marine CV, COLREGs risk & **GTA-6 synthetic data factory** | Buoy (94.1% mAP@50), COLREGs vessels (66.1% mAP@50), SAR (83.9% mAP@50), optical horizon HUD, [`perception/synthetic/`](perception/synthetic/) 6-DOF Blender + ControlNet sim-to-real factory |
| [`sim_web/`](sim_web/) | **Mariner** 60 Hz interactive browser simulator | Zero-dependency HTML/JS USV COLREGs obstacle avoidance demo with live obstacle drag/drop and CPA threat rings |
| [`scripts/`](scripts/) | End-to-end VRX flowchart simulation & video capture suite | [`record_flowchart_videos.py`](scripts/record_flowchart_videos.py) reproducing all 8 flowchart scenarios + master compilation reel on Gazebo Harmonic |
| [`notebooks/`](notebooks/) | One-click Google Colab GPU build, CUDA, SITL & sea-trial notebook | [`AHSC_VRX_Colab_Build_and_SITL.ipynb`](notebooks/AHSC_VRX_Colab_Build_and_SITL.ipynb) |
| [`tests/`](tests/) | Automated offline verification suite | Tests safety arbitrator invariants, differential thrust mixing, COLREGs risk rules, horizon fitting, YAML configs, and ArduPilot safety params |

---

## Visual Demonstrations & Model Benchmarks

### Simulation & Autonomous Maneuvering
| Gazebo Survey Line Loop & Smooth Turns | Gazebo COLREGs Obstacle Evasion | Mariner Interactive 60 Hz Browser Sim |
| :---: | :---: | :---: |
| ![Survey Loop](docs/assets/survey_loop.png) | ![Obstacle Evasion](docs/assets/evasion.png) | ![Mariner Browser Sim](docs/assets/mariner_sim.png) |

### Trained Marine Computer Vision (`YOLOv11m` — NVIDIA H100 Validation)

| Module | Dataset | Precision | Recall | mAP@50 | mAP@50-95 |
|---|---|---:|---:|---:|---:|
| **Type 1: Navigation Buoys** | `ARG-NCTU/KS_Buoy_dataset_2025` | 97.51% | 89.90% | **94.07%** | 64.10% |
| **Type 2: COLREGs Vessels & Buoys** | `SPSCD + Singapore Maritime Dataset + KS_Buoy` | 75.60% *(82.5% peak)* | 60.40% | **66.10%** | 41.60% |
| **Type 3: Maritime SAR / Floating Targets** | `Voxel51/AFO-Aerial_Floating_Objects` (1280 px) | 83.18% | 77.87% | **83.85%** | 37.93% |
| **Type 4: Optical Horizon & Bearing HUD** | RANSAC Horizon + 3-Zone Segmentation + Azimuth | Sub-degree optical roll/pitch & target bearing overlay | — | — | — |

| Buoy Detection (94.1% mAP@50) | COLREGs Vessels & Craft | Maritime SAR Targets | Optical Horizon & Bearing HUD |
| :---: | :---: | :---: | :---: |
| ![Buoy Detection](docs/assets/yolo11m_type1_buoy_detection.png) | ![COLREGs Vessels](docs/assets/yolo11m_type2_colregs_vessels.png) | ![SAR Swimmer](docs/assets/yolo11m_type3_sar_swimmer.png) | ![Horizon HUD](docs/assets/yolo11m_type4_horizon_segmentation_hud.png) |

*(Weight checkpoints are tracked separately in [`perception/weights/README.md`](perception/weights/README.md) to keep the Git repository lightweight.)*

### Verified Colab Sea-Trial, CUDA & SITL Benchmarks (Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic)

Reproducible end-to-end build, simulation, and telemetry verification notebook: [`notebooks/AHSC_VRX_Colab_Build_and_SITL.ipynb`](notebooks/AHSC_VRX_Colab_Build_and_SITL.ipynb) [![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Amandeep-Tridel/ahsc-autonomy/blob/main/notebooks/AHSC_VRX_Colab_Build_and_SITL.ipynb)

| Benchmark | Configuration | Measured Result |
|---|---|---|
| **Full VRX Sea Trial (3-Leg + Crossing Vessel + RTB)** | Colab `G4` (RTX PRO 6000 Blackwell, OGRE 2 EGL) · Fossen LOS + clustered COLREGs (`88°` hysteresis) | **`7/7` WPs** (`309.184 m` path), **`0.0%` stutter**, `1.759 m` clear-leg XTE RMS, `6.199 m` min CPA, `0` E-stops |
| **CUDA Bathymetry (`usv_bathymetry`)** | `nvcc` 13.0 (`bathymetry_kernels.cu`) · yaw-rotated 512-beam swath | **`88.093%`** grid coverage (`353,280` pts) in sea trial; **`0.12 ms` mean ping** (`4.27M` kernel beams/s) |
| **ArduPilot SITL + MAVROS2 + `ardupilot_gazebo`** | `ardurover` (`motorboat` & `JSON:127.0.0.1`) + `libArduPilotPlugin.so` | Armed `GUIDED`, `SERVO1 [1449–1672]` / `SERVO3 [1450–1597]`, `12.873 m` GPS motion, `EMERGENCY_STOP → HOLD` |
| **NeckLink CNS & NLTP Link (`necklink_reflex_node`)** | `necklink-cns` (`v3.0.1`, `usv_t200`) + `pynltp` (`v1.6.1` `RS(12,8)` Cauchy FEC) | **`1,400`** closed-loop reflex steps (`53000018`); **`2,052 / 2,076` (`98.84%`)** packet recovery at 15% loss |

![VRX Sea Trial Telemetry Summary](docs/assets/sea_trial_telemetry_summary.png)

### VRX Simulation Videos (Full Sea Trial & All 8 Flowcharts)

All 10 `1280×720` H.264 MP4 recordings were captured directly from live **Virtual RobotX (VRX) / Gazebo Harmonic + ROS 2 Jazzy** physics runs with hardware OGRE 2 EGL rendering and synchronized HUD + schematic overlays corresponding to [`Amandeep-Tridel/-AHSC-USV-Flow-Diagrams`](https://github.com/Amandeep-Tridel/-AHSC-USV-Flow-Diagrams). Browse directly in [`docs/videos/`](docs/videos/) or download all recordings from **[Release `v1.1.0-vrx-videos`](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/tag/v1.1.0-vrx-videos)** (script: [`scripts/record_flowchart_videos.py`](scripts/record_flowchart_videos.py)).

#### Featured Full-Run Recordings

| Recording | Preview *(click to open MP4)* | Verified Metrics & Direct Download |
|---|---|---|
| **Master 8-Flowchart Compilation Reel** (`00_ahsc_all_8_flowcharts_master.mp4`, `15.3 MiB`) | [![Master 8-Flowchart Reel](docs/assets/flowcharts/fc01_keyframe.png)](docs/videos/00_ahsc_all_8_flowcharts_master.mp4) | All 8 flowcharts back-to-back with title cards (`2,596` live VRX frames) · [Repo MP4](docs/videos/00_ahsc_all_8_flowcharts_master.mp4) · [Direct Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/00_ahsc_all_8_flowcharts_master.mp4) · [`flowcharts_report.json`](docs/videos/flowcharts_report.json) |
| **Complete Real-Life Sea Trial** (`usv_seatrial_complete.mp4`, `11.2 MiB`) | [![VRX Full Sea Trial](docs/assets/flowcharts/seatrial_03_vessel_cross.png)](docs/videos/usv_seatrial_complete.mp4) | `7/7` WPs + RTB (`309.18 m`), `0.0%` stutter, `88.093%` CUDA bathy, `1,400` NeckLink steps, `98.84%` `pynltp` FEC · [Repo MP4](docs/videos/usv_seatrial_complete.mp4) · [Direct Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/usv_seatrial_complete.mp4) · [`seatrial_report.json`](docs/videos/seatrial_report.json) |

#### All 8 Flowchart Simulation Videos

| # | Flowchart | Preview *(click for MP4)* | Live VRX Verification & Download |
|---:|---|---|---|
| **01** | **High-Level System Architecture** | [![FC01 Architecture](docs/assets/flowcharts/fc01_keyframe.png)](docs/videos/01_high_level_architecture.mp4) | All 4 tiers live (GPS/IMU/LiDAR/Cam + ROS 2 + CUDA `63,488` pts + `necklink_reflex_node` + Twin Pods) · [MP4](docs/videos/01_high_level_architecture.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/01_high_level_architecture.mp4) |
| **02** | **Mission Execution Flow** | [![FC02 Mission Flow](docs/assets/flowcharts/fc02_keyframe.png)](docs/videos/02_mission_execution_flow.mp4) | `START_CHECK → SURVEY_MODE → OBSTACLE_AVOID → INFILL_RESURVEY → RETURN_TO_BASE → STATION_KEEP_END` · [MP4](docs/videos/02_mission_execution_flow.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/02_mission_execution_flow.mp4) |
| **03** | **Bathymetric Data Processing Pipeline** | [![FC03 Bathymetry](docs/assets/flowcharts/fc03_keyframe.png)](docs/videos/03_bathymetric_pipeline.mp4) | Live CUDA `nvcc` 512-beam swath (`65,024` pts, `5,267` cells, `45.72%` local grid), Motion Comp → SVP → CUBE → QC · [MP4](docs/videos/03_bathymetric_pipeline.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/03_bathymetric_pipeline.mp4) |
| **04** | **Sensor Fusion & Localization** | [![FC04 Localization](docs/assets/flowcharts/fc04_keyframe.png)](docs/videos/04_sensor_fusion_localization.mp4) | `EKF_FUSION_LOCK → GPS_OUTAGE_DEAD_RECKON` (8 s GPS blackout) `→ EKF_FUSION_LOCK` recovery · [MP4](docs/videos/04_sensor_fusion_localization.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/04_sensor_fusion_localization.mp4) |
| **05** | **Obstacle Avoidance & COLREGs** | [![FC05 COLREGs](docs/assets/flowcharts/fc05_keyframe.png)](docs/videos/05_obstacle_avoidance_colregs.mp4) | Live LiDAR + crossing vessel CPA/TCPA (`LOW_MONITOR → HIGH_COLREGS_AVOID → RETURN_TO_SURVEY`) + NeckLink loom telemetry · [MP4](docs/videos/05_obstacle_avoidance_colregs.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/05_obstacle_avoidance_colregs.mp4) |
| **06** | **Power Management** | [![FC06 Power](docs/assets/flowcharts/fc06_keyframe.png)](docs/videos/06_power_management.mp4) | Live `power_management` C++ SOC cascade: `NORMAL (100–50%) → ECONOMY (50–30%) → LOW_POWER (30–15% RTB) → CRITICAL (5%)` · [MP4](docs/videos/06_power_management.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/06_power_management.mp4) |
| **07** | **Communications & Telemetry** | [![FC07 Comms](docs/assets/flowcharts/fc07_keyframe.png)](docs/videos/07_comms_telemetry.mp4) | `GOOD → POOR → LOST → RECONNECT` link sweep with live `pynltp` `RS(12,8)` FEC (`408/408` = `100.0%` recovery) + local store-and-forward flush · [MP4](docs/videos/07_comms_telemetry.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/07_comms_telemetry.mp4) |
| **08** | **Safety & Emergency Handling** | [![FC08 Safety](docs/assets/flowcharts/fc08_keyframe.png)](docs/videos/08_safety_emergency.mp4) | Live `safety_monitor` C++ escalation: `OK → WARNING → ERROR_DEGRADED → CRITICAL_E1_ESTOP → CRITICAL_E2_RTB → CRITICAL_E3_STATION_KEEP` · [MP4](docs/videos/08_safety_emergency.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.1.0-vrx-videos/08_safety_emergency.mp4) |

### Physics-Locked GTA-6 Synthetic Marine Data & Neural Sim-to-Real ([`perception/synthetic/`](perception/synthetic/))

100% cloud-runnable (Google Colab `A100` / `G4` / `L4`, zero local GPU needed) **2-stage marine synthetic data factory** combining **real 6-DOF Gerstner wave hydrodynamics + headless Blender 4.2 Cycles GPU raytracing** with **Depth-Locked `SDXL + ControlNet-Depth` neural sim-to-real**:

- **Verified Sim-to-Real Domain-Gap Proof (`NVIDIA A100-SXM4-40GB`, `60` multi-weather 6-DOF frames, `239` pixel-exact targets across all 6 AHSC classes & WMO Sea States 1–4):**
  - Real-world pretrained **YOLOv11m** (`yolo11m.pt`, zero synthetic fine-tuning) zero-shot recall on all `115` GT vessels jumped from **`49.57%` (raw Cycles CGI) → `72.17%` (Depth-Locked GTA-6 Sim-to-Real)** (**`+22.60 pp` / `+45.6%` relative**), while preserving **`0.763` mean IoU** against exact 3D raytraced pixel bounding boxes and **`0.60°` median optical horizon roll error**.
- **Ready-to-Train Dataset & Clean Videos:** Download the complete 60-frame Ultralytics YOLOv11m dataset archive (`ahsc_synth_yolo_bundle.tar.gz`) and clean MP4s from **[Release `v1.2.0-gta6-synthetic`](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/tag/v1.2.0-gta6-synthetic)** ([`synth_stage1_physics_report.json`](docs/videos/synth_stage1_physics_report.json) · [`synth_stage2_gta6_report.json`](docs/videos/synth_stage2_gta6_report.json)).

![6-Weather Physics-Locked GTA-6 Synthetic Showcase](docs/assets/synthetic/gallery_gta6_6weather_showcase.png)

| Synthetic Sim-to-Real Video | Preview *(click for MP4)* | Verified Metrics & Direct Download |
|---|---|---|
| **6-DOF Hydrodynamics → GTA-6 4-Panel Sequence** (`09_ahsc_physics_to_gta6_sequence.mp4`, `1.24 MiB`) | [![6-DOF Physics to GTA-6](docs/assets/synthetic/seq_4panel_clean_keyframe.png)](docs/videos/09_ahsc_physics_to_gta6_sequence.mp4) | Sea State 3 Gerstner waves + Rule 15 crossing trawler + buoy + SAR swimmer + live **NeckLink CNS** (`CRUISE_HOME → DODGE_LOOM`, `100.0%` `pynltp` FEC) · [Repo MP4](docs/videos/09_ahsc_physics_to_gta6_sequence.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.2.0-gta6-synthetic/09_ahsc_physics_to_gta6_sequence.mp4) |
| **Live VRX Gazebo Sea Trial → GTA-6 Ocean** (`10_vrx_gazebo_to_gta6_seatrial.mp4`, `514 KB`) | [![VRX Gazebo to GTA-6](docs/assets/synthetic/vrx_to_gta6_clean_keyframe.png)](docs/videos/10_vrx_gazebo_to_gta6_seatrial.mp4) | Real VRX Gazebo Harmonic WAM-V sea trial restyled with Depth-Anything-V2 + SDXL ControlNet-Depth · [Repo MP4](docs/videos/10_vrx_gazebo_to_gta6_seatrial.mp4) · [Download](https://github.com/Amandeep-Tridel/ahsc-autonomy/releases/download/v1.2.0-gta6-synthetic/10_vrx_gazebo_to_gta6_seatrial.mp4) |

---

## Quick Start

### 1. Run the Offline Verification Suite (Windows / Linux — No ROS 2 Required)
```bash
pytest -v tests/ perception/tests/
python autopilot/scripts/mavlink_safety_check.py --audit-params autopilot/params/ahsc_aquilon_catamaran.param
```

### 2. Launch the Interactive Browser USV Simulator (Zero Dependencies)
```bash
cd sim_web/docs
python -m http.server 8080
# Open http://localhost:8080
```

### 3. Build & Run the ROS 2 Jazzy + Gazebo / VRX + ArduPilot SITL Stack (Ubuntu 24.04)
```bash
# Build all 11 ROS 2 packages (auto-detects CUDA nvcc)
./ros2_ws/scripts/build_ws.sh
source ros2_ws/install/setup.bash

# Option A: Standalone AHSC ROS 2 bringup (headless by default; add enable_rviz:=true on desktop)
ros2 launch usv_gazebo bringup.launch.py

# Option B: ArduPilot Rover/Boat SITL + Virtual RobotX (VRX) wave/wind integration
./autopilot/scripts/launch_ardupilot_sitl.sh gazebo-vrx          # Terminal 1
ros2 launch usv_vrx_integration vrx_ahsc_bringup.launch.py       # Terminal 2
```

---

## Roadmap (SITL → HIL → Harbour → Sea Trials)

1. **Milestone 1 (Architecture & ICD Freeze):** Finalize `PDD Rev-1` & `ICD Rev-1` wire specs (rim-drive ESC protocol, PEMS/genset CAN/Modbus register map, selected AIS/LiDAR/360° camera/RF transceivers).
2. **SITL Marine Validation:** Run full Sea State 3 survey-line adherence, Sea State 4 transit/RTB, dynamic COLREGs evasion, and 1-hr comms-loss failsafe tests in **VRX + ArduPilot Rover SITL**.
3. **Bench HIL Bring-Up:** Cube/Pixhawk frontseat + Jetson Orin backseat + manual RC override + independent hardware RF E-stop contactor + PEMS fault-injection bench harness.
4. **Harbour & Sea Trials:** Rim-drive PID tuning, `>= 6 km` LOS + 4G failover verification, acoustic warning range checks, 360° day/night HUD latency checks, and IHO S-44 survey validation.

---

## Maintainer

**Amandeep Bains** ([@Amandeep-Tridel](https://github.com/Amandeep-Tridel))
