# Frontseat Autopilot — ArduPilot Rover/Boat

This directory defines the **deterministic frontseat layer** for the AHSC catamaran USV, running **ArduPilot Rover/Boat (4.5+)** on a marine-hardened flight controller (CubePilot Cube Orange+ / Pixhawk 6X class).

## Why Frontseat–Backseat Separation?

Across commercial survey USVs (such as GEOxyz GeoDrone 6800) and international autonomous surface vessel platforms (Maritime RobotX / NUS Bumblebee), separating low-level deterministic control from high-level autonomy is essential for maritime safety:

| Layer | Hardware | Software | Authority & Guarantees |
|---|---|---|---|
| **Hardware Safety** | Independent RF E-Stop Receiver + Safety Contactor Relay | Hardwired (no OS) | Physically opens thruster ESC power / enable lines on E-stop or hard fault |
| **Frontseat (Autopilot)** | Cube Orange+ / Pixhawk 6X | ArduPilot Rover/Boat | Twin rim-drive differential mixing, heading/speed stabilization, manual RC override, geofence, critical battery RTL, >1 hr comms-loss RTL |
| **Backseat (Autonomy PC)** | NVIDIA Jetson Orin | ROS 2 Jazzy + YOLOv11m + CUDA | Multi-sensor fusion (LiDAR + Camera + AIS + EKF), COLREGs avoidance, survey-aware speed/turn control, CUDA bathymetry QC |

If the Backseat Jetson reboots, freezes, or loses a perception node, the Frontseat ArduPilot controller immediately detects the dropped velocity/heartbeat stream and transitions cleanly to **HOLD** or **RTL (Return to Base)** while keeping manual RC override available at all times.

## Parameter Baselines

- [`params/ahsc_aquilon_catamaran.param`](params/ahsc_aquilon_catamaran.param): Production baseline for a `<6 m` series-hybrid catamaran with twin differential rim-drive electric pods (no rudders), dual-GNSS yaw, 6 km geofence, and 3600 s lost-comms RTL.
- [`params/sitl_vrx_boat.param`](params/sitl_vrx_boat.param): SITL overlay for rapid Gazebo / VRX testing.

## Quick Verification

### 1. Offline Parameter Safety Audit (Works on Windows / Linux)
```bash
python autopilot/scripts/mavlink_safety_check.py --audit-params autopilot/params/ahsc_aquilon_catamaran.param
```

### 2. Launch ArduPilot Rover SITL (Ubuntu 24.04 + ArduPilot)
```bash
# Standalone motorboat SITL
./autopilot/scripts/launch_ardupilot_sitl.sh motorboat

# Coupled to Gazebo / Virtual RobotX (VRX) JSON plugin
./autopilot/scripts/launch_ardupilot_sitl.sh gazebo-vrx
```

### 3. Verify Live MAVLink Heartbeat
```bash
python autopilot/scripts/mavlink_safety_check.py --connect udp:127.0.0.1:14550
```
