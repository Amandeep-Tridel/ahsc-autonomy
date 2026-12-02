# Reference Architecture Benchmark Studies

Before locking the AHSC autonomy stack, four leading commercial, open-source, and competitive maritime autonomy ecosystems were audited and synthesized. All four independently converge on a **modular Frontseat (ArduPilot Rover/Boat) + Backseat (ROS 2)** architecture.

---

## 1. ArduPilot Rover / Boat (`ardupilot.org`)

- **Role:** Proven, open-source real-time marine autopilot firmware supporting differential-thrust boats (`FRAME_CLASS=2`, `ThrottleLeft`/`ThrottleRight`) with zero rudder dependency.
- **Why Adopted as Frontseat:**
  - Native **EKF3** supporting dual-antenna moving-baseline GNSS yaw (critical on metal/hybrid hulls where motor currents disturb magnetometers).
  - Mature **L1 cross-track guidance**, bow-into-current loiter (`LOIT_TYPE=1`), polygon/circle geofencing, and deterministic **RTL (Return to Launch/Base)** failsafes on GCS heartbeat loss, RC loss, or critical battery.
  - Native **MAVLink2 / MAVROS2 / DDS** interfaces allowing a ROS 2 companion computer to run `GUIDED` velocity/waypoint commands while ArduPilot enforces hard safety envelopes.
  - Full **SITL (Software-in-the-Loop)** support with Gazebo and Virtual RobotX (VRX).

---

## 2. GEOxyz GeoDrone 6800 (`geoxyz.eu`)

- **Platform Profile:** 6.97 m × 2.49 m offshore/nearshore hydrographic survey USV (2,500 kg hull, 500 kg payload, 4 kn survey speed, 8 kn max speed, moonpool with Kongsberg EM2040P MBES, SBG Navsight-E MRU/INS, Valeport SVP winch, Class B AIS, PTZ/low-light IP cameras, Doodle Labs Wi-Fi/mesh + Siyi RC).
- **Autopilot & Software Stack:**
  - **Core:** **`ArduPilot + ROS`**
  - **Operator Control:** Mission Planner, QGroundControl, UGS, MAVProxy
  - **Hydrographic Integration:** **QINSy, HYPACK, PDS, NAVAQ**
- **Direct Takeaway for AHSC:**
  - Commercial offshore hydrographic survey operators rely on **`ArduPilot + ROS`** in production rather than locked black-box autopilots.
  - Using the same open-source core guarantees smooth integration with **HYPACK / QINSy** survey workflows, rapid local maintainability, full ownership of IP, and high domestic/indigenous content without recurring foreign autopilot license lock-in.

---

## 3. Maritime RobotX & Virtual RobotX (`robotx.org` / VRX)

- **Scope:** International maritime autonomy benchmark emphasizing full-autonomy navigation through buoy channels, dynamic obstacle avoidance, port/infrastructure inspection, acoustic localization, and multi-domain operations with zero human intervention once runs begin.
- **Virtual RobotX (VRX):** Open-source Gazebo + ROS 2 marine simulation environment (developed with Open Robotics and NPS) modeling realistic **wave fields, wind gusts, buoyancy, added-mass hydrodynamics, twin-thruster WAM-V physics, LiDAR, stereo/monocular cameras, GPS, and IMU**.
- **Direct Takeaways for AHSC:**
  - **Hardware Safety Separation:** Isolated propulsion vs. avionics power buses and a mandatory **hardwired wireless Remote E-Stop relay** independent of the primary telemetry link.
  - **Simulation-First Verification:** Running our AHSC ROS 2 stack + ArduPilot Rover SITL against VRX wave/wind profiles lets us validate Sea State 3 survey track-keeping and Sea State 4 transit/RTB stability before cutting metal or risking hardware on open water (`ros2_ws/src/usv_vrx_integration/`).

---

## 4. NUS Bumblebee Autonomous Systems (`bumblebee.sg` / BBASV)

- **Track Record:** **1st Place Champion at Maritime RobotX 2026** (Marina Bay, Singapore — their 3rd Autonomy Challenge title across 21 international teams).
- **Key Software & Systems Practices Adopted:**
  1. **Containerized Modular ROS 2 Stack:** Decoupled perception, state estimation, planning, and actuation nodes on edge GPU compute (NVIDIA Jetson Orin class), preventing single-node crashes from taking down vehicle control.
  2. **Frontseat Autopilot & Bridge Isolation:** Low-level propulsion control and safety override stay isolated from high-level perception/mission scripts via standardized MAVLink/CAN bridges.
  3. **Behavior Trees for Reactive Mission Logic:** Structuring mission states (transit → survey → COLREGs avoid → warn → resume → RTB) as composable behavior trees rather than brittle nested conditionals, making fault recovery auditable and extensible.
  4. **Operator Trust & Diagnostic Overlays:** Streaming live camera feeds overlaid with bounding boxes, class labels, azimuth bearings, and risk states (matching our `perception/ahsc_vision/` HUD) so shore operators can verify autonomy intent in real time.

---

## 5. Architecture Comparison Matrix

| Criterion | Proprietary Black-Box Autopilot | Custom Microcontroller From Scratch | **AHSC Adopted: ArduPilot + ROS 2** |
|---|---|---|---|
| Proven Marine Survey Track Record | High | Low (high NRE & risk) | **High** (GeoDrone 6800, commercial & naval USVs) |
| Upfront License / NRE Cost | High (£50k–£70k+ typical) | High engineering time | **Zero license cost** (open-source) |
| Local IP Ownership & Indigenous Content | Low (foreign black box) | High | **High** (100% locally owned ROS 2 stack + open frontseat) |
| HYPACK / QINSy & QGC Compatibility | Vendor-dependent | Custom build required | **Native** (MAVLink + NMEA/UDP survey bridge) |
| COLREGs Vision + LiDAR + AIS Extensibility | Restricted by vendor API | High | **Full** (ROS 2 Jazzy + YOLOv11m + CUDA) |
| Pre-Water SITL (Gazebo / VRX) | Limited | Difficult | **Native** (ArduPilot SITL + VRX wave/wind physics) |
