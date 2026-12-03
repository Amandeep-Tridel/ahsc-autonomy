# AHSC Autonomy — Unified Autonomous Hydrographic Survey Craft Stack

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![ArduPilot Rover/Boat](https://img.shields.io/badge/Autopilot-ArduPilot%20Rover%2FBoat-1E88E5)](https://ardupilot.org/rover/)
[![Virtual RobotX (VRX)](https://img.shields.io/badge/Sim-Gazebo%20%7C%20VRX-FF6F00)](https://robotx.org/)
[![YOLOv11m Marine Vision](https://img.shields.io/badge/Perception-YOLOv11m%20%2B%20COLREGs-10B981)](perception/README.md)
[![CUDA Bathymetry](https://img.shields.io/badge/Bathymetry-CUDA%20CUBE%20QC-76B900)](ros2_ws/src/usv_bathymetry)
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Amandeep-Tridel/ahsc-autonomy/blob/main/notebooks/AHSC_VRX_Colab_Build_and_SITL.ipynb)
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
- **Layer 2 (Backseat — `ros2_ws/`):** **ROS 2 Jazzy** runs 15-DOF EKF localization, automated lawnmower survey execution, CPA/TCPA COLREGs collision avoidance, hybrid PEMS/fault supervision, **Virtual RobotX (VRX)** marine wave/wind integration, and an optional **MOOS-IvP** C++ bridge.
- **Layer 3 (Perception & CUDA — `perception/` & `usv_bathymetry`):** Trained **YOLOv11m** marine vision models (buoys, COLREGs vessels, SAR/floating targets, optical sea-sky horizon & bearing HUD) + **CUDA** real-time multibeam beamforming, motion compensation, SVP ray tracing, and CUBE gridding.

---

## Repository Structure

| Directory | Contents | Highlights |
|---|---|---|
| [`docs/architecture/`](docs/architecture/) | Unified system diagrams, benchmark analysis & survey-aware design | 8 Mermaid diagrams ([`SYSTEM_ARCHITECTURE.md`](docs/architecture/SYSTEM_ARCHITECTURE.md)), [`BENCHMARK_STUDIES.md`](docs/architecture/BENCHMARK_STUDIES.md) (ArduPilot, GeoDrone 6800, RobotX/VRX, NUS Bumblebee), [`SURVEY_AWARE_INTELLIGENCE.md`](docs/architecture/SURVEY_AWARE_INTELLIGENCE.md) |
| [`docs/milestone-1/`](docs/milestone-1/) | Formal Milestone 1 engineering baseline documents | [`PDD_Rev1_Autonomy_Navigation_Comms.md`](docs/milestone-1/PDD_Rev1_Autonomy_Navigation_Comms.md), [`ICD_Rev1_Subsystem_Interfaces.md`](docs/milestone-1/ICD_Rev1_Subsystem_Interfaces.md), [`REQUIREMENTS_TRACEABILITY_MATRIX.md`](docs/milestone-1/REQUIREMENTS_TRACEABILITY_MATRIX.md) |
| [`ros2_ws/`](ros2_ws/) | **12 ROS 2 Jazzy packages** (`hydro-usv-ros2` + ArduPilot + VRX) | `usv_ardupilot_bridge`, `usv_vrx_integration`, `usv_navigation`, `usv_control`, `usv_obstacle`, `usv_safety`, `usv_bathymetry` (CUDA), `usv_sensors`, `usv_description`, `usv_gazebo`, `usv_msgs`, `moos_bridge` |
| [`autopilot/`](autopilot/) | Frontseat **ArduPilot Rover/Boat** params, SITL & safety tools | Twin rim-drive catamaran `.param` baseline, VRX SITL overlay, SITL launcher, offline & live MAVLink safety auditor |
| [`perception/`](perception/) | **YOLOv11m** marine computer vision & COLREGs risk engine | Buoy (94.1% mAP@50), COLREGs vessels (66.1% mAP@50), SAR (83.9% mAP@50), optical horizon HUD, ROS 2 obstacle bridge |
| [`sim_web/`](sim_web/) | **Mariner** 60 Hz interactive browser simulator & MOOS–ROS 2 bridge | Zero-dependency HTML/JS USV avoidance demo with live obstacle drag/drop, CPA threat rings, and C++ `CMOOSCommClient` bridge |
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
# Build all 12 ROS 2 packages
./ros2_ws/scripts/build_ws.sh
source ros2_ws/install/setup.bash

# Option A: Standalone AHSC Gazebo Sim bringup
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
