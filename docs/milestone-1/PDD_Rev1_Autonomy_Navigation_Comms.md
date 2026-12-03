# Preliminary Design Document (PDD — Rev 1)
## AHSC Autonomy, Navigation, Communication & Safety Systems

**Document Status:** Rev 1 — Milestone 1 Baseline  
**Platform Class:** `< 6 m` Series-Hybrid Catamaran Autonomous Hydrographic Survey Craft (AHSC)  
**Core Stack:** ArduPilot Rover/Boat (Frontseat) + ROS 2 Jazzy (Backseat) + YOLOv11m Vision + CUDA Bathymetry  

---

## 1. Purpose & System Scope

This Preliminary Design Document establishes the baseline architecture for the AHSC Autonomy, Navigation, Command/Control/Communication (C3), and Safety subsystems. It covers:

1. Overall autonomy and mission management architecture across Remote, Supervised, and Autonomous operating modes.
2. Autonomous navigation, dual-GNSS/INS localization, and sensor fusion strategy.
3. Multi-sensor COLREGs collision avoidance, acoustic warning, navigation lights, and 360° day/night situational awareness.
4. Multi-mode shore-to-vessel C3 architecture and fail-safe Return-to-Base (RTB) behavior.
5. Pre-planned survey-line execution (HYPACK / QINSy interoperability), fault detection, and mission recovery.
6. Autonomy ↔ Hybrid Power & Energy Management System (PEMS) ↔ Genset interaction, fault response, and fire/emergency shutdown logic.

---

## 2. Platform & Operational Envelope

| Parameter | Baseline Specification |
|---|---|
| Hull Form & Envelope | Catamaran, LOA `< 6.0 m`, Beam `<= 3.0 m`, Draft `<= 1.0 m`, Displacement `<= 3.0 t` |
| Propulsion Topology | Diesel-Electric Series Hybrid; twin fixed-axis rim-drive electric pods (differential thrust, no rudders) |
| Energy System | 48V DC bus, field-swappable LiFePO4 battery bank (`~43-58 kWh`) + closed-loop cooled marine diesel genset (`7.7-10.5 kW`) |
| Speed Profile | Survey: `4-5 kn` (`2.0-2.6 m/s`), Cruise/Endurance: `8 kn` (`4.1 m/s`), Max: `10 kn` (`5.14 m/s`) |
| Sea State Envelope | Survey Operations: up to **Sea State 3**; Transit & RTB: up to **Sea State 4** |
| Operating Temperature | `5 deg C` to `50 deg C` (marine IP-rated enclosures & connectors) |

---

## 3. Three-Tier Deterministic Safety & Autonomy Architecture

To ensure marine safety without sacrificing modern perception and survey intelligence, authority is strictly partitioned across three layers:

### 3.1 Layer 0 — Independent Hardware Safety Layer
- Hardwired emergency relay / thruster contactor controlled by an independent RF Emergency-Stop link (separate frequency/bearer from primary C2) and vessel-mounted manual E-stop pushbuttons.
- Direct hardware interlocks for genset fire detection and critical over-temperature fuel cutoff.
- Isolated power distribution separating high-current thruster buses from sensitive avionics/compute rails.

### 3.2 Layer 1 — Frontseat Autopilot (ArduPilot Rover/Boat on Cube / Pixhawk)
- Owns real-time differential thruster mixing (`SERVO1=ThrottleLeft`, `SERVO3=ThrottleRight`), slew-rate limiting, heading/speed stabilization, and manual RC override.
- Runs internal **EKF3** with dual-antenna moving-baseline GNSS yaw (avoiding hull/motor magnetic interference).
- Enforces **hard safety boundaries autonomously**, even if the high-level ROS 2 computer crashes or reboots:
  - Polygon & radial geofence (`FENCE_ENABLE=1`).
  - GCS lost-communications Return-to-Base (`FS_GCS_TIMEOUT=3600 s`).
  - Critical battery voltage/SOC Return-to-Base (`BATT_FS_CRT_ACT=2`).
  - Stale backseat command watchdog (`> 0.5 s` without valid `GUIDED` command → `HOLD` / `RTL`).

### 3.3 Layer 2 & 3 — Backseat Autonomy & Edge AI (ROS 2 Jazzy on NVIDIA Jetson Orin)
- **Localization (`usv_navigation`):** 15-DOF EKF (`robot_localization`) fusing RTK/DGPS, IMU/MRU, and DVL at 50 Hz.
- **Mission Management (`usv_control`, `usv_vrx_integration`):** Fossen LOS lawnmower survey orchestration handling pre-planned survey lines, turn-rate sonar gating, collision avoidance interruption, automatic line resumption, and Return-to-Base (RTB), paired with the optional `necklink_reflex_node` loom guard & `pynltp` FEC telemetry bridge.
- **Perception (`perception/ahsc_vision`, `usv_obstacle`):** Multi-sensor fusion of 3D/2D LiDAR, 360° day/night camera (YOLOv11m buoy/COLREGs vessel/SAR detector + optical horizon HUD), and Class B AIS.
- **Bathymetric QC (`usv_bathymetry`):** CUDA-accelerated MBES beamforming, motion compensation, SVP ray tracing, outlier removal, and real-time CUBE coverage checks.
- **Frontseat Bridge (`usv_ardupilot_bridge`):** Deterministic `SafetyArbitrator` translating `/usv/control/cmd_vel` into bounded MAVLink2 `GUIDED` setpoints over MAVROS2.

---

## 4. Operating Modes

| Mode | Control Authority | Active Features |
|---|---|---|
| **1. Remote Control (Manual)** | Direct Shore RC / Joystick -> ArduPilot `MANUAL` | Immediate operator override at all times; geofence & E-stop remain active |
| **2. Supervised Autonomy** | Backseat executes lines & proposes maneuvers; Operator confirms / adjusts via GCS | Live 360° video + AIS + HUD; operator can trigger remote acoustic horn, pause line, or override heading |
| **3. Fully Autonomous (Level 3)** | Backseat executes full survey mission + autonomous COLREGs avoidance + acoustic warning + line recovery | Zero continuous operator input required; Frontseat enforces failsafe RTB if comms lost `> 1 hr` or critical fault occurs |
| **4. Fail-Safe / Emergency** | Frontseat ArduPilot `HOLD` / `RTL` or Hardware Contactor Cut | Triggered by E-stop, comms timeout, critical battery, genset fire, or unrecoverable subsystem fault |

---

## 5. Collision Avoidance, Situational Awareness & Warning Systems

1. **Multi-Sensor Detection Envelope:**
   - **AIS (0–20 km):** Macro traffic tracking (MMSI, position, SOG, COG) for early crossing/head-on awareness.
   - **360° Day/Night Camera + YOLOv11m (0–500 m):** Classifies non-AIS vessels (fishing boats, small craft, sailing yachts), navigation buoys, floating debris, and persons-in-water (SAR), computing optical azimuth bearing and monocular range. Streams live annotated video/images to the shore station.
   - **Marine LiDAR (0–100 m):** Exact metric range and contour extraction for fixed obstructions, jetties, moored craft, and unlit hazards in low visibility.
2. **COLREGs (1972) Compliance Engine:**
   - Computes Closest Point of Approach (**CPA**) and Time to CPA (**TCPA**) for every tracked target.
   - Evaluates **Rule 14** (Head-On → alter course to starboard), **Rule 15/17** (Crossing → give-way to starboard-bow vessels, pass astern), **Rule 13** (Overtaking), and **Rule 18** (vessel hierarchy / SAR priority).
   - Executes smooth, low-aggressiveness avoidance arcs, pauses sonar logging if turn rate exceeds `2 deg/s`, and automatically rejoins the interrupted survey line once clearance is restored.
3. **Acoustic Warning & Navigation Lights:**
   - **Acoustic Alarm / Marine Horn:** Triggered both **autonomously** (when TCPA/CPA breaches warning threshold or vessel enters close-quarters zone) and **remotely** by the shore operator to warn incoming vessels.
   - **Navigation Lights:** COLREGs-compliant masthead/port/starboard/stern lights plus status/autonomous-mode indicator strobes linked to frontseat mode state.

---

## 6. Command, Control & Communication (C3) Architecture

- **Primary Link (LOS Radio / IP Mesh):** Minimum operational range `>= 6 km` line-of-sight; carries low-latency MAVLink2 telemetry, operator overrides, AIS tracks, and adaptive-bitrate situational video.
- **Secondary Link (4G / LTE / GPRS):** Automatic failover beyond direct LOS or during RF multipath fading; prioritizes C2 heartbeat, telemetry, and periodic frame snapshots over full video.
- **Bandwidth Priority Tiers:**
  1. *High Priority:* E-stop, mode commands, heartbeats, emergency alarms.
  2. *Medium Priority (1–2 Hz):* Pose, speed, heading, battery/PEMS/genset status, AIS/obstacle list.
  3. *Low Priority (Adaptive):* 360° camera video stream, real-time MBES coverage preview, bulk log sync.
- **Lost-Communications Logic:** If both primary and secondary links drop, the vessel buffers telemetry and continues safe local survey execution up to the configured mission timeout; if loss exceeds **1 hour (`3600 s`)**, Frontseat ArduPilot unconditionally executes **Return-to-Base (RTL)** along the safe return corridor.

---

## 7. Hybrid PEMS / Genset Interaction & Automatic Fault Response

Autonomy continuously monitors the PEMS and marine diesel genset over CAN/Modbus (`ICD-03`) and executes deterministic degraded-mode transitions:

| Fault Condition | Detection Source | Automated System Response |
|---|---|---|
| **Coolant / Engine Over-Temperature** | Genset ECU / PEMS temp sensor | Immediately unload & shut down genset; transition to **Safe Return (Battery-Only)**; alert operator |
| **Exhaust Over-Temp / High Back-Pressure** | Exhaust thermal & pressure sensors | Immediate genset shutdown + fuel solenoid close; transition to **Safe Return (Battery-Only)** |
| **Low Fuel Level** | Fuel tank level sensor (`< 15%`) | Complete current line if safe or abort survey; transition to **Safe Return (Battery-Only)** |
| **Fire Detection (Machinery Space)** | Thermal / smoke / optical fire sensor | **Emergency Shutdown:** hard-cut genset & fuel valve, trigger fire suppression (if fitted), isolate affected bus, alert operator, execute safe Hold or Battery-Only RTB if safe |
| **Low Battery SOC (`< 20%`)** | BMS / PEMS | Shed non-critical survey payloads (disable MBES), command PEMS genset start, execute **Safe Return (Genset-Only / Hybrid RTB)** |
| **Single Pod / ESC Fault** | ESC telemetry / current asymmetry | Reduce speed limit, notify operator, abort survey, hold station or limp-home under operator supervision |
| **Backseat Jetson Crash / Freeze** | MAVLink heartbeat timeout (`> 0.5 s`) | Frontseat ArduPilot zeroes velocity and enters **HOLD**, followed by **RTL** if unrecovered |

---

## 8. Survey Execution & Hydrographic Integration

- **Pre-Planned Survey Lines:** Accepts standard line files (`.lnw` / GeoJSON / QGC `.waypoints`) exported from **HYPACK** or **QINSy** and converts them into smooth lawnmower tracks with calibrated turn radii.
- **Live QA/QC Telemetry:** Streams real-time MBES swath coverage, ping density, vessel motion state, and sensor health to the Operator Station so the hydrographer can monitor and adjust sonar parameters during autonomous runs.
- **Fault Recovery:** Tracks exact completed line segments; after any obstacle deviation, temporary sensor dropout, or mode pause, the mission manager resumes seamlessly from the interrupted segment with configurable overlap.

---

## 9. Verification & Validation Roadmap

| Stage | Environment | Key Validation Objectives |
|---|---|---|
| **Stage 1: Unit & Algorithm Tests** | Local CI (`pytest`, offline param audit) | COLREGs rules, safety arbitrator invariants, differential thrust mixing, ArduPilot safety parameter audit |
| **Stage 2: SITL Marine Simulation** | ROS 2 Jazzy + **Virtual RobotX (VRX)** / Gazebo + **ArduPilot Rover SITL** | Sea State 3 survey track accuracy, Sea State 4 transit/RTB stability, dynamic COLREGs evasion, 1-hr/30-s comms-loss RTL, stale-backseat watchdog |
| **Stage 3: Bench HIL Rig** | Cube/Pixhawk + Jetson Orin + RC override + Hardware E-Stop Relay + Simulated ESC/PEMS/AIS | Hardware watchdog timing, mode transitions, real MAVLink2 UART throughput, PEMS fault injection |
| **Stage 4: Harbour Engineering Trials** | Sheltered harbour / nearshore waters | Differential rim-drive PID tuning, `>= 6 km` LOS + 4G handover, 360° day/night video latency, acoustic horn range, live obstacle evasion & survey resume |
| **Stage 5: Full Sea Trials** | Operational nearshore & harbour-traffic environments | Full endurance (`12 hr @ 8 kn` hybrid profile), Sea State 3 IHO S-44 MBES accuracy, autonomous hybrid mode transitions, end-to-end acceptance |
