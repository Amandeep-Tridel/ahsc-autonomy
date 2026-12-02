# Survey-Aware Autonomy Intelligence

Generic USVs follow waypoints blindly without knowing whether the multibeam sonar is collecting valid hydrographic data. AHSC elevates the ROS 2 backseat into a **"Survey-Aware" autonomy layer** that closes the loop between real-time bathymetry, vessel kinematics, hybrid power state, and the ArduPilot frontseat.

---

## 1. Turn-Rate Sonar Gating (Clean Turns, Zero Corrupted Swaths)

During end-of-line U-turns driven by differential rim-drive thrust, roll/yaw transients degrade multibeam beam geometry and introduce outer-beam artifacts.

- **Closed-Loop Sequence:**
  1. Frontseat ArduPilot streams attitude and yaw rate at 20 Hz (`SR2_EXTRA1=20`) to the ROS 2 backseat.
  2. When `|rate_of_turn| > 2.0 deg/s` (or cross-track error exceeds survey-line lock tolerance), the Survey State node emits `PAUSE_LOGGING` to the hydrographic DAS (HYPACK / QINSy).
  3. Once the vessel settles onto the next parallel survey line (`|rate_of_turn| < 0.5 deg/s`, heading locked), the node emits `RESUME_LOGGING`.

## 2. Real-Time Bathymetric QC & Holiday Infill Replanning

Implemented across `ros2_ws/src/usv_bathymetry/` (CUDA kernels) and `ros2_ws/src/usv_control/`:

- **Onboard GPU Processing:** Incoming 512-beam MBES pings undergo CUDA beamforming, MRU motion compensation, SVP ray tracing, statistical outlier filtering, and real-time CUBE gridding.
- **IHO S-44 Quality Monitoring:** The QC monitor tracks sounding density, Total Vertical Uncertainty (TVU), and swath overlap in real time.
- **Adaptive Action:**
  - If ping density drops in deeper water or Sea State 3 heave, backseat automatically reduces target survey speed (e.g., `4.5 kn -> 3.0 kn`) via clamped `/usv/control/cmd_vel` commands.
  - If a COLREGs evasion maneuver leaves an unmapped gap ("holiday polygon"), the gap coordinates are queued for an automatic infill pass before returning to base.

## 3. Energy- & Acoustic-Aware Hybrid Coordination

Because AHSC uses a **diesel-electric series hybrid** propulsion system (marine diesel genset + 48V LiFePO4 battery bank + twin rim-drive electric pods):

- **Acoustic Quiet Mode on Survey Lines:** Whenever battery SOC is above the quiet-survey threshold (`> 60%`), the autonomy layer requests `GENSET_STANDBY` from the PEMS during active acoustic lines so zero engine vibration reaches the MBES transducer.
- **Opportunistic Recharge on Transits:** During long transits or turns between survey blocks, PEMS runs the diesel genset at its optimal efficiency point to top up the 48V DC bus.
- **Endurance-Aware Mission Validation:** Pre-mission and live energy estimates continuously compare remaining battery + fuel energy against remaining line length plus RTB reserve margin.

## 4. Deterministic Watchdog Contract

The high-level Survey-Aware layer **never bypasses frontseat safety**:

- Backseat sends continuous MAVLink heartbeat + bounded `GUIDED` setpoints at 20 Hz (`usv_ardupilot_bridge`).
- If the Jetson freezes, crashes, or stops publishing for `> 0.5 s`, ArduPilot stops executing stale commands and transitions safely to `HOLD` or `RTL` under deterministic frontseat control.
