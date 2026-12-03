# AHSC Autonomous Surface Vehicle — Unified System Architecture

This document defines the unified **Frontseat–Backseat autonomy architecture** for an Autonomous Hydrographic Survey Craft (AHSC): a `<6 m` series-hybrid catamaran with twin rim-drive electric pods designed for precision multibeam/single-beam bathymetry in harbours, nearshore waters, and congested coastal environments.

It unifies:
- **Layer 0 (Hardware Safety):** Independent RF E-stop contactor & power-bus isolation.
- **Layer 1 (Frontseat Autopilot):** **ArduPilot Rover/Boat** for deterministic low-level actuation, manual RC override, geofence, and fail-safe Return-to-Base (RTB).
- **Layer 2 (Backseat Autonomy):** **ROS 2 Jazzy** running 15-DOF EKF localization, Fossen LOS survey execution + RTB, COLREGs collision avoidance, hybrid PEMS supervision, and **NeckLink CNS / `pynltp`** reflex & FEC telemetry.
- **Layer 3 (Edge AI & GPU Acceleration):** **YOLOv11m** multi-task marine perception + **CUDA** real-time multibeam bathymetric processing and IHO S-44 quality control.

---

## 1. End-to-End Frontseat–Backseat Architecture

```mermaid
graph TB
    subgraph Shore["OPERATOR CONTROL STATION (Shore / Mothership)"]
        GCS["Mission Control & Telemetry<br/>QGroundControl / Mission Planner"]
        HYDRO_UI["Hydrographic QA/QC<br/>HYPACK / QINSy + Live Coverage"]
        VISION_UI["Situational Awareness<br/>360 deg Day/Night Video + AIS + HUD"]
        RC_ESTOP["Manual RC Override &<br/>Independent Hardware RF E-Stop"]
    end

    subgraph Comms["COMMUNICATION LINKS"]
        RF["Primary LOS Radio / Mesh<br/>Range >= 6 km | Low Latency"]
        CELL["Secondary 4G/LTE/GPRS<br/>Extended Range Fallback"]
        KILL_RF["Dedicated E-Stop RF Link<br/>Independent of Primary C2"]
    end

    subgraph USV["AHSC ONBOARD SYSTEMS (<6 m Series-Hybrid Catamaran)"]
        subgraph SafetyHW["LAYER 0: HARDWARE SAFETY"]
            ESTOP["Hardwired Safety Contactor<br/>Thruster Enable Cut + Fire Interlock"]
        end

        subgraph Sensors["NAVIGATION, HYDROGRAPHIC & PERCEPTION SENSORS"]
            NavSens["Navigation:<br/>Dual-GNSS RTK/DGPS, IMU, MRU, DVL"]
            HydroSens["Hydrographic:<br/>MBES, SBES, SVS, Auto SVP Winch"]
            PercSens["Perception & Traffic:<br/>LiDAR, 360 deg Day/Night Camera, AIS"]
        end

        subgraph Backseat["LAYER 2 & 3: BACKSEAT COMPUTE (NVIDIA Jetson Orin)"]
            ROS2["ROS 2 Jazzy Stack<br/>EKF | Survey Ctrl | COLREGs | Safety"]
            VISION["YOLOv11m Marine Vision<br/>Buoy | Vessels | SAR | Horizon HUD"]
            CUDA["CUDA Bathymetry Engine<br/>Beamform | Motion Comp | SVP | CUBE"]
            NECK["NeckLink CNS + pynltp<br/>Reflex Looming Guard | RS(12,8) FEC"]
        end

        subgraph Frontseat["LAYER 1: FRONTSEAT AUTOPILOT (Cube / Pixhawk)"]
            ARDU["ArduPilot Rover / Boat<br/>Differential Pod Mixing | Heading/Speed<br/>Geofence | Watchdog | Auto RTL"]
        end

        subgraph Actuation["PROPULSION, HYBRID POWER & ALERTING"]
            PODS["Twin Rim-Drive Electric Pods<br/>Differential Thrust (No Rudder)"]
            PEMS["Hybrid PEMS + 48V LiFePO4<br/>+ Marine Diesel Genset"]
            WARN["Nav Lights + Acoustic Alarm<br/>(Autonomous & Remote Horn)"]
        end
    end

    GCS --> RF
    HYDRO_UI --> RF
    VISION_UI --> CELL
    GCS --> CELL
    RC_ESTOP --> KILL_RF

    KILL_RF --> ESTOP
    RF --> ARDU
    RF --> ROS2
    CELL --> ROS2

    NavSens --> ARDU
    NavSens --> ROS2
    PercSens --> VISION
    PercSens --> ROS2
    HydroSens --> CUDA

    VISION --> ROS2
    CUDA --> ROS2
    NECK <--> ROS2
    ROS2 <-->|"MAVLink2 / MAVROS2<br/>(Heartbeat + GUIDED cmd_vel)"| ARDU

    ARDU --> ESTOP
    ESTOP --> PODS
    PEMS <--> ROS2
    PEMS --> PODS
    ROS2 --> WARN
    ARDU --> WARN
```

---

## 2. Mission Execution & Fault-Recovery State Machine

```mermaid
flowchart TD
    Start(["MISSION START"]) --> PreCheck{"Pre-Arm &<br/>System Checks OK?"}
    PreCheck -->|NO| Abort["ABORT / HOLD"]
    PreCheck -->|YES| Transit["TRANSIT TO SURVEY AREA<br/>(ArduPilot AUTO / GUIDED)"]
    Transit --> Arrived{"Arrived at<br/>Start of Line?"}
    Arrived -->|NO| Transit
    Arrived -->|YES| Survey["SURVEY LINE EXECUTION<br/>(MBES/SBES Active)"]

    Survey --> ObsCheck{"COLREGs Threat<br/>or Obstacle?"}
    ObsCheck -->|YES| Avoid["Execute COLREGs Evasion<br/>+ Trigger Acoustic Warning<br/>+ Pause Sonar on High Turn Rate"]
    Avoid --> Clear{"Danger Clear?"}
    Clear -->|NO| Avoid
    Clear -->|YES| Rejoin["Rejoin Survey Line<br/>& Resume Logging"]
    Rejoin --> Survey

    Survey --> FaultCheck{"Comms >1 hr OR<br/>Critical Battery/Fault?"}
    FaultCheck -->|YES| RTB_Fault["FAIL-SAFE RETURN TO BASE<br/>(Frontseat ArduPilot RTL)"]

    Survey --> QualCheck{"Real-Time IHO S-44<br/>Holiday / Density Drop?"}
    QualCheck -->|YES| SlowOrFlag["Reduce Speed / Queue<br/>Infill Resurvey Line"]
    SlowOrFlag --> Survey

    Survey --> Done{"All Lines<br/>Complete?"}
    Done -->|NO| Survey
    Done -->|YES| CovCheck{"Coverage<br/>Meets Target?"}
    CovCheck -->|NO| Resurvey["Execute Queued<br/>Infill Lines"]
    Resurvey --> Survey
    CovCheck -->|YES| RTB_Norm["RETURN TO BASE"]
    RTB_Norm --> Home{"At Home<br/>Waypoint?"}
    Home -->|YES| Loiter["Station-Keep (Bow-to-Current)"]
    Loiter --> End(["MISSION COMPLETE"])
```

---

## 3. CUDA Bathymetric Processing & Survey Quality Pipeline

```mermaid
flowchart TD
    MBES["MULTIBEAM SONAR<br/>(200-400 kHz, 512 beams @ 5 Hz)"] --> Raw["Raw Beam Data<br/>Range, Angle, Backscatter"]
    Raw --> Step1["Step 1: Beam Forming<br/>(CUDA Kernel)"]
    MRU["MRU Motion Data<br/>(Roll, Pitch, Heave, Heading)"] --> Step2
    Step1 --> Step2["Step 2: Motion Compensation<br/>(CUDA Kernel)"]
    SVP["SVS / Auto SVP Winch<br/>Sound Velocity Profile"] --> Step3
    Step2 --> Step3["Step 3: SVP Ray Tracing<br/>(CUDA Refraction Correction)"]
    EKF["Fused Pose (50 Hz)<br/>GNSS-RTK + IMU + DVL"] --> Step4
    Step3 --> Step4["Step 4: Georeferencing<br/>(X, Y, Z Depth)"]
    Step4 --> Step5["Step 5: Statistical Outlier Filter<br/>(CUDA Kernel)"]

    Step5 --> Grid["Real-Time CUBE Grid<br/>(CUDA)"]
    Step5 --> DAS["DAS Logger<br/>(HYPACK / QINSy Compatible)"]
    Step5 --> Display["Shore Coverage Preview"]

    Grid --> QC["Real-Time Quality Audit<br/>(Density, TVU/THU, Holidays)"]
    QC --> QOK{"Quality OK?"}
    QOK -->|YES| Continue["Maintain Survey Speed"]
    QOK -->|NO| Replan["Slow Down / Insert Infill Line"]
```

---

## 4. Sensor Fusion & Localization (15-DOF EKF)

```mermaid
flowchart TD
    GPS["Dual-GNSS RTK/DGPS<br/>(10 Hz Pos + Moving-Baseline Yaw)"] --> TF
    IMU["IMU / MRU<br/>(100 Hz Orientation & Rates)"] --> TF
    COMPASS["Magnetometer Backup<br/>(20 Hz)"] --> TF
    DVL["DVL<br/>(5 Hz Ground/Water Velocity)"] --> TF

    TF["Coordinate & Lever-Arm Transform<br/>Lat/Lon -> UTM | Sensor -> base_link"] --> EKF
    EKF["15-DOF Extended Kalman Filter<br/>(robot_localization + ArduPilot EKF3)<br/>Pos, Vel, Orient, Angular Rates, Accel"]

    EKF --> Out["Fused Odometry (50 Hz)<br/>/usv/navigation/odometry & /tf"]
    Out --> Nav["Guidance & Line Following"]
    Out --> Bathy["Bathymetry Georeferencing"]
    Out --> Telemetry["Shore GCS & DAS Telemetry"]
```

---

## 5. Multi-Sensor Obstacle Detection, Vision & COLREGs Avoidance

```mermaid
flowchart TD
    LiDAR["3D/2D Marine LiDAR<br/>(0-100 m Exact Range)"] --> Fusion
    Cam["360 deg Day/Night Camera<br/>(0-500 m Visual/Thermal)"] --> YOLO["YOLOv11m Marine Vision<br/>Buoy | Vessels | SAR | Horizon HUD"]
    YOLO --> VisionRisk["Optical Bearing & COLREGs Risk<br/>(Rule 14/15/17/18 + SAR P1/P2)"]
    VisionRisk --> Fusion
    AIS["Class B AIS Transponder<br/>(0-20 km Vessel SOG/COG/MMSI)"] --> Fusion

    Fusion["Multi-Sensor Track Fusion<br/>(/usv/safety/obstacles)"] --> CPA["CPA / TCPA Threat Analysis"]
    CPA --> Risk{"Risk Level?"}
    Risk -->|NOMINAL| Monitor["Log & Continue Survey"]
    Risk -->|CAUTION / WARNING| COLREG["COLREGs Maneuver Planner<br/>Head-On | Crossing | Overtaking"]
    Risk -->|CRITICAL| EvadeUrgent["Immediate Evasion +<br/>Trigger Acoustic Alarm"]

    COLREG --> Bridge["Safety Arbitrator<br/>(usv_ardupilot_bridge)"]
    EvadeUrgent --> Bridge
    Bridge --> Ardu["ArduPilot GUIDED Execution<br/>(Clamped Yaw & Surge)"]
    Ardu --> Resume["Clear Threat -> Rejoin Survey Line"]
```

---

## 6. Series-Hybrid Power & Energy Management (PEMS)

```mermaid
flowchart TD
    Genset["Marine Diesel Genset<br/>(7.7-10.5 kW Continuous)<br/>Closed-Loop Liquid Cooled"] --> Rect["Rectified 48V DC Bus"]
    Batt["Field-Swappable 48V LiFePO4<br/>(43-58 kWh Nominal)"] <--> Rect

    Rect --> PEMS["Power & Energy Management System<br/>(SOC, Fuel, Temp, Load Sharing)"]
    PEMS --> Pods["Twin Rim-Drive Pods<br/>(2 x 8-11 kW Input)"]
    PEMS --> Compute["Autonomy & Hydrography<br/>(Jetson, Cube, MBES, LiDAR, Comms)"]
    PEMS --> Aux["Safety & Hotel Loads<br/>(Nav Lights, Horn, Cameras, Bilge)"]

    PEMS --> Mode{"Hybrid Mode /<br/>Fault State?"}
    Mode -->|">60% SOC (Quiet Survey)"| Elec["ELECTRIC QUIET MODE<br/>Genset OFF | Zero Drivetrain Vibration"]
    Mode -->|"30-60% SOC"| Hybrid["SERIES HYBRID MODE<br/>Genset Optimal-RPM Recharge"]
    Mode -->|"Genset Fault / Low Fuel"| BattRTB["SAFE RETURN (BATTERY-ONLY)<br/>Reduce Speed -> RTB"]
    Mode -->|"Low Battery (<20%)"| GenRTB["SAFE RETURN (GENSET-ONLY / RTB)<br/>Shed Non-Critical Loads -> RTB"]
    Mode -->|"Fire / Exhaust Over-Temp"| EShut["EMERGENCY GENSET SHUTDOWN<br/>Close Fuel Solenoid -> Safe Hold/RTB"]
```

---

## 7. Multi-Mode Communication & Telemetry Failover

```mermaid
flowchart TD
    subgraph Onboard["ONBOARD TELEMETRY MANAGER"]
        P1["Priority 1 (Critical)<br/>E-Stop, Mode Cmds, Heartbeat"]
        P2["Priority 2 (Navigation)<br/>Pose, AIS, PEMS/Genset, Alerts (1-2 Hz)"]
        P3["Priority 3 (Payload)<br/>Video Streams, MBES QC Grids"]
        P1 --> LinkMgr["Link Quality Monitor & Router"]
        P2 --> LinkMgr
        P3 --> LinkMgr
    end

    LinkMgr --> LOS["Primary LOS RF / IP Mesh<br/>(>= 6 km Line-of-Sight)"]
    LinkMgr --> LTE["Backup 4G / LTE / GPRS<br/>(Beyond-LOS Coverage)"]
    LOS --> Shore["Shore Operator Station"]
    LTE --> Shore

    LinkMgr --> State{"Link Health?"}
    State -->|Good| Full["Full Telemetry + Video + QC"]
    State -->|Degraded| Essential["Drop Video -> Keep C2 + AIS + Health"]
    State -->|"Lost < 1 hr"| Continue["Continue Mission Locally + Buffer Logs"]
    State -->|"Lost >= 1 hr"| AutoRTB["Frontseat ArduPilot Triggers<br/>Mandatory Return-to-Base (RTL)"]
```

---

## 8. Safety, Watchdog & Emergency Procedures

```mermaid
flowchart TD
    subgraph Monitors["ALWAYS-ACTIVE SAFETY MONITORS"]
        M1["Frontseat Watchdog<br/>(ArduPilot Geofence, RC/GCS Heartbeat)"]
        M2["Backseat Safety Monitor<br/>(ROS 2 Collision, Depth, Weather)"]
        M3["PEMS / Genset Interlocks<br/>(Over-Temp, Exhaust Back-Pressure, Fire)"]
    end

    Monitors --> Eval["Safety Severity Evaluation"]
    Eval -->|OK| Normal["Normal Operations"]
    Eval -->|WARNING| Warn["Log Event + Alert Operator"]
    Eval -->|ERROR| Degrade["Degraded Mode<br/>Reduce Speed / Pause Survey"]
    Eval -->|CRITICAL| Emerg["EMERGENCY RESPONSE"]

    Emerg --> E1["Imminent Collision / Hardware E-Stop<br/>1. Open Thruster Contactor / HOLD<br/>2. Sound Acoustic Alarm<br/>3. Broadcast Distress Alert"]
    Emerg --> E2["Comms Lost >1 hr / Critical Power<br/>1. Frontseat RTL to Home<br/>2. Shed Non-Critical Payloads<br/>3. Maintain COLREGs Watch"]
    Emerg --> E3["Engine Fire / Exhaust Over-Temp<br/>1. Kill Genset & Fuel Valve<br/>2. Switch to Battery-Only Safe RTB<br/>3. Alert Operator Immediately"]
```
