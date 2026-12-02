# Interface Control Document (ICD — Rev 1)
## AHSC Autonomy, Navigation, Propulsion, Hybrid Power, Hydrography & C3 Interfaces

**Document Status:** Rev 1 — Milestone 1 Baseline  
**Coordinate Convention:** ROS 2 Backseat uses **ENU / FLU** (`+X` Forward, `+Y` Port, `+Z` Up); ArduPilot Frontseat uses **NED / FRD** (`+X` Forward, `+Y` Starboard, `+Z` Down). All frame conversions are strictly encapsulated inside `MAVROS2` and `usv_ardupilot_bridge`.

---

## 1. Interface Overview Map

```mermaid
flowchart LR
    OCS["Shore Operator Station<br/>(QGC + HYPACK/QINSy + Video)"] <-->|"ICD-06: LOS RF >=6km<br/>+ 4G/LTE Backup"| COMMS["Onboard C3 Router"]
    COMMS <-->|"Ethernet / UDP"| BACK["Backseat PC<br/>(Jetson Orin | ROS 2)"]
    COMMS <-->|"MAVLink2 Telemetry"| FRONT["Frontseat Autopilot<br/>(Cube/Pixhawk | ArduPilot)"]
    BACK <-->|"ICD-01: UART/Eth<br/>MAVLink2 / MAVROS2"| FRONT
    FRONT -->|"ICD-02: PWM / CAN<br/>via Hardware E-Stop"| PODS["Twin Rim-Drive Pods<br/>& ESCs"]
    PEMS["Hybrid PEMS &<br/>Diesel Genset"] <-->|"ICD-03: CAN / Modbus"| BACK
    PEMS -->|"Batt/Fault Telemetry"| FRONT
    SENS["GNSS-INS, MRU, DVL,<br/>LiDAR, AIS, 360 Cam"] -->|"ICD-04: Eth / Serial / CAN"| BACK
    SENS -->|"Dual-GNSS & AIS"| FRONT
    BACK <-->|"ICD-05: Ethernet<br/>NMEA / UDP / s7k"| DAS["Hydrographic DAS/DPS<br/>(MBES/SBES/SVP)"]
    BACK -->|"GPIO / Relay"| WARN["Acoustic Horn &<br/>Nav Lights"]
```

---

## 2. Detailed Subsystem Interface Definitions

### ICD-01: Backseat (ROS 2 Jetson) ↔ Frontseat (ArduPilot Cube/Pixhawk)

| Attribute | Specification |
|---|---|
| **Physical Link** | Dedicated shielded UART (`TELEM2`, `921600 bps`) or onboard Ethernet (DDS / MAVLink2 UDP) |
| **Protocol** | MAVLink 2.0 via `MAVROS2` (or native ArduPilot ROS 2 DDS bridge) |
| **Backseat → Frontseat** | `SET_POSITION_TARGET_LOCAL_NED` (`/mavros/setpoint_velocity/cmd_vel`, 20 Hz), `COMMAND_LONG` (`DO_SET_MODE`, `DO_SET_RELAY` for horn/lights), `MISSION_ITEM_INT` (RTB / waypoint sync), `HEARTBEAT` (1 Hz) |
| **Frontseat → Backseat** | `HEARTBEAT` / `SYS_STATUS` (5 Hz), `GLOBAL_POSITION_INT` & `LOCAL_POSITION_NED` (10 Hz), `ATTITUDE` (20 Hz), `VFR_HUD` (10 Hz), `RC_CHANNELS` (5 Hz), `BATTERY_STATUS` (2 Hz) |
| **Watchdog Contract** | Backseat command timeout `> 0.5 s` → zero velocity & `HOLD`; sustained fault → `RTL`. Frontseat RC manual stick input overrides Backseat instantaneously (`< 50 ms`). |

---

### ICD-02: Frontseat ↔ Twin Rim-Drive Pod ESCs & Hardware E-Stop

| Attribute | Specification |
|---|---|
| **Physical Link** | Opto-isolated PWM (`1100-1900 us`, `1500 us` neutral) or redundant CAN / DroneCAN to Port & Starboard ESCs *(exact ESC bus frozen in Milestone 1 hardware lock)* |
| **Channel Mapping** | `SERVO1 = 73 (ThrottleLeft / Port Pod)`, `SERVO3 = 74 (ThrottleRight / Starboard Pod)` |
| **Hardware E-Stop Interlock** | Independent 24V/48V safety contactor coil driven by dedicated RF E-Stop receiver + deck E-Stop mushroom switches + machinery fire interlock. Opening contactor physically drops thruster enable/power regardless of software state. |
| **ESC Telemetry Feedback** | Motor RPM, phase current, controller temperature, fault flags (over-current, stall, thermal derate) reported to PEMS & Backseat at 5–10 Hz. |

---

### ICD-03: Autonomy ↔ Hybrid PEMS & Marine Diesel Genset

| Attribute | Specification |
|---|---|
| **Physical Link** | Galvanically isolated CAN bus (`J1939` / custom CAN IDs) or `RS-485 Modbus RTU` |
| **PEMS/Genset → Autonomy (2–5 Hz)** | 48V DC bus voltage/current, LiFePO4 pack SOC/SOH/cell max temp, genset state (`OFF`/`CRANK`/`RUN`/`FAULT`), genset kW output, fuel tank level (`%`), coolant temp, exhaust gas temp, exhaust back-pressure, machinery fire alarm bit, bilge water-ingress bit |
| **Autonomy → PEMS (Event / 1 Hz)** | Requested hybrid mode (`QUIET_ELECTRIC`, `SERIES_HYBRID`, `FORCE_GENSET_STOP`, `LOAD_SHED_SURVEY`), mission endurance budget status |
| **Hardwired Safety Signals** | Fire alarm & critical exhaust over-temp hardwired directly to genset fuel-shutoff solenoid (software notified in parallel, never in the critical cut loop). |

---

### ICD-04: Autonomy ↔ Navigation, Perception & Alerting Sensors

| Sensor / Actuator | Physical Interface | Protocol / Format | Rate | Consumer(s) |
|---|---|---|---|---|
| **Dual-GNSS RTK / DGPS + INS/MRU** | Ethernet / RS-422 | NMEA 0183 (`GGA`, `HDT`, `VTG`, `ZDA`) + Binary IMU/TSS1/SBF | 10–100 Hz | Frontseat EKF3, Backseat EKF, Hydrographic DAS |
| **Doppler Velocity Log (DVL)** | Ethernet / RS-232 | PD6 / NMEA / ROS 2 driver | 5 Hz | Backseat EKF (`/usv/sensors/dvl`) |
| **Marine LiDAR** | Gigabit Ethernet | UDP PointCloud (`sensor_msgs/PointCloud2` / `LaserScan`) | 10–20 Hz | Backseat `usv_obstacle` |
| **360° Day/Night Camera Suite** | Gigabit Ethernet (PoE) | RTSP / H.264 / ONVIF + Raw frames | 15–30 fps | Backseat `ahsc_vision` (YOLOv11m) + Shore Video Stream |
| **Class B AIS Transponder** | RS-422 / NMEA 2000 | NMEA 0183 `AIVDM` / `AIVDO` | Event / 1 Hz | Frontseat (`AIS_TYPE=1`) + Backseat Fusion + Shore GCS |
| **Acoustic Warning Horn** | Isolated Relay DO | 24V Digital Output (Dual trigger: Backseat GPIO & Frontseat Aux Relay) | Event | Autonomous COLREGs + Remote Shore Trigger |
| **Navigation & Status Lights** | Isolated Relay DO | 24V Digital Outputs (COLREGs Nav Lights + Autonomy Mode Strobe) | State-linked | Frontseat Mode / Operator Station |

---

### ICD-05: Autonomy ↔ Hydrographic Data Acquisition & Processing (DAS / DPS)

| Attribute | Specification |
|---|---|
| **Physical Link** | Dedicated onboard Gigabit Ethernet VLAN (isolated from thruster/C3 traffic) |
| **Supported Survey Suites** | **HYPACK**, **QINSy** (and standard NMEA/UDP survey interfaces) |
| **DAS → Autonomy** | Pre-planned survey line geometry (`.lnw` / waypoint list), MBES ping health/status, real-time swath width & coverage QC metrics, SVP cast request triggers |
| **Autonomy → DAS** | Real-time fused navigation (`NMEA GGA/HDT/VTG` + 1PPS/NTP sync), **Turn-Rate Sonar Gate** (`PAUSE_LOGGING` / `RESUME_LOGGING` when `|yaw_rate| > 2 deg/s`), obstacle-deviation markers, active line ID |
| **Data Pipeline** | `MBES / SBES / MRU / SVS / SVP -> Onboard DAC (Full Raw Storage) -> CUDA Real-Time QC Grid -> Compressed Coverage Preview to Shore DPS` |

---

### ICD-06: Vessel ↔ Shore Operator Control Station (C3)

| Attribute | Specification |
|---|---|
| **Primary Bearer** | Marine LOS IP Mesh / RF Radio (`>= 6 km` range, dual-diversity antennas) |
| **Secondary Bearer** | Industrial 4G / LTE / GPRS cellular router with automatic link failover & VPN tunnel |
| **Ports & Streams** | `UDP 14550/14551`: MAVLink2 C2 & QGroundControl/Mission Planner; `TCP/UDP Survey VLAN`: HYPACK/QINSy remote QC monitor; `RTSP/WebRTC`: Adaptive-bitrate 360° Day/Night + YOLOv11m HUD video |
| **Latency & Failover** | Primary C2 target `< 150 ms` RTT; automatic video downgrade on SNR drop; `3600 s` dual-link loss triggers Frontseat mandatory `RTL` |

---

## 3. Open Interface Freeze Items (Milestone 1 Hardware Lock)

The following vendor-dependent wire details are tracked for closure prior to Milestone 2 hardware bring-up:
1. Exact Rim-Drive Pod ESC control protocol (`CANopen` / `J1939` / `PWM` / `RS-485`) and feedback frame layout.
2. Selected PEMS controller and marine diesel genset ECU register map (CAN DBC or Modbus address table).
3. Final bill of materials for the 360° day/night camera suite, marine LiDAR model, and primary LOS RF radio transceiver.
4. Confirm HYPACK vs. QINSy primary license for onboard DAC line-import automation.
