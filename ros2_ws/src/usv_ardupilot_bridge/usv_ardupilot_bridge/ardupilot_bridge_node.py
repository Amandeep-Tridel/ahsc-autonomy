"""ArduPilot Rover/Boat Frontseat-Backseat Bridge Node.

Implements deterministic arbitration between the high-level ROS 2 autonomy stack
(Backseat) and ArduPilot Rover/Boat via MAVROS2 (Frontseat):

- Forwards velocity commands only when frontseat is connected, armed, in GUIDED
  mode, backseat command age is fresh, and no emergency stop is active.
- Clamps surge velocity and yaw rate to hull/rim-drive propulsion safe limits.
- Enforces configurable lost-communications timeout -> automatic RTL/RTB request.
- Immediately zeroes setpoints and requests HOLD/RTL on emergency stop.

The core arbitration logic (`SafetyArbitrator`) is intentionally decoupled from
`rclpy` so it can be unit-tested offline on any OS without a ROS 2 runtime.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class BridgeConfig:
    """Operational safety envelope for the frontseat-backseat bridge."""

    max_surge_mps: float = 5.14          # ~10 knots max operational speed
    max_reverse_mps: float = 1.50        # Conservative astern thrust limit
    max_yaw_rate_rps: float = 0.65       # ~37 deg/s max differential turn rate
    cmd_timeout_sec: float = 0.50        # Stale backseat cmd_vel timeout
    comms_loss_rtb_sec: float = 3600.0   # 1-hour lost-comms Return-to-Base threshold
    critical_battery_pct: float = 15.0   # Mandatory RTL battery threshold
    guided_mode_name: str = "GUIDED"
    hold_mode_name: str = "HOLD"
    rtl_mode_name: str = "RTL"


@dataclass(frozen=True)
class FrontseatState:
    """Snapshot of ArduPilot frontseat health and mode."""

    connected: bool = False
    armed: bool = False
    mode: str = "MANUAL"


@dataclass(frozen=True)
class VelocitySetpoint:
    """Clamped body-frame velocity command for MAVROS."""

    linear_x: float
    angular_z: float
    permitted: bool
    reason: str
    requested_mode: Optional[str] = None


class SafetyArbitrator:
    """Deterministic frontseat-backseat command arbitrator."""

    def __init__(self, config: Optional[BridgeConfig] = None) -> None:
        self.config = config or BridgeConfig()

    def _clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def arbitrate(
        self,
        frontseat: FrontseatState,
        desired_surge_mps: float,
        desired_yaw_rate_rps: float,
        cmd_age_sec: float,
        comms_age_sec: float,
        emergency_active: bool,
        battery_pct: Optional[float] = None,
    ) -> VelocitySetpoint:
        """Compute safe MAVROS velocity output and any mandatory mode transition."""
        cfg = self.config

        if not frontseat.connected:
            return VelocitySetpoint(0.0, 0.0, False, "FRONTSEAT_DISCONNECTED")

        if emergency_active:
            req_mode = cfg.hold_mode_name if frontseat.mode != cfg.hold_mode_name else None
            return VelocitySetpoint(0.0, 0.0, False, "EMERGENCY_STOP", requested_mode=req_mode)

        if comms_age_sec >= cfg.comms_loss_rtb_sec:
            req_mode = cfg.rtl_mode_name if frontseat.mode != cfg.rtl_mode_name else None
            return VelocitySetpoint(0.0, 0.0, False, "COMMS_LOSS_RTB", requested_mode=req_mode)

        if battery_pct is not None and battery_pct <= cfg.critical_battery_pct:
            req_mode = cfg.rtl_mode_name if frontseat.mode != cfg.rtl_mode_name else None
            return VelocitySetpoint(0.0, 0.0, False, "CRITICAL_BATTERY_RTB", requested_mode=req_mode)

        if not frontseat.armed:
            return VelocitySetpoint(0.0, 0.0, False, "FRONTSEAT_DISARMED")

        if frontseat.mode.upper() != cfg.guided_mode_name:
            return VelocitySetpoint(0.0, 0.0, False, f"NON_GUIDED_MODE:{frontseat.mode}")

        if cmd_age_sec > cfg.cmd_timeout_sec:
            return VelocitySetpoint(0.0, 0.0, False, "BACKSEAT_CMD_STALE")

        surge = self._clamp(desired_surge_mps, -cfg.max_reverse_mps, cfg.max_surge_mps)
        yaw = self._clamp(desired_yaw_rate_rps, -cfg.max_yaw_rate_rps, cfg.max_yaw_rate_rps)
        return VelocitySetpoint(surge, yaw, True, "OK")


def _run_ros2_node() -> None:
    """Entry point when executed inside a ROS 2 Jazzy environment."""
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TwistStamped
    from std_msgs.msg import Bool, String
    from mavros_msgs.msg import State
    from mavros_msgs.srv import SetMode

    class ArduPilotBridgeNode(Node):
        def __init__(self) -> None:
            super().__init__("ardupilot_bridge_node")
            self.declare_parameter("max_surge_mps", 5.14)
            self.declare_parameter("max_reverse_mps", 1.50)
            self.declare_parameter("max_yaw_rate_rps", 0.65)
            self.declare_parameter("cmd_timeout_sec", 0.50)
            self.declare_parameter("comms_loss_rtb_sec", 3600.0)
            self.declare_parameter("critical_battery_pct", 15.0)
            self.declare_parameter("control_rate_hz", 20.0)

            cfg = BridgeConfig(
                max_surge_mps=float(self.get_parameter("max_surge_mps").value),
                max_reverse_mps=float(self.get_parameter("max_reverse_mps").value),
                max_yaw_rate_rps=float(self.get_parameter("max_yaw_rate_rps").value),
                cmd_timeout_sec=float(self.get_parameter("cmd_timeout_sec").value),
                comms_loss_rtb_sec=float(self.get_parameter("comms_loss_rtb_sec").value),
                critical_battery_pct=float(self.get_parameter("critical_battery_pct").value),
            )
            self.arbitrator = SafetyArbitrator(cfg)
            self.frontseat = FrontseatState()
            self.emergency_active = False
            self.desired_cmd: Tuple[float, float] = (0.0, 0.0)
            self.last_cmd_time = self.get_clock().now()
            self.last_gcs_time = self.get_clock().now()
            self.last_mode_req_time = self.get_clock().now()

            self.create_subscription(State, "/mavros/state", self._on_mavros_state, 10)
            self.create_subscription(TwistStamped, "/usv/control/cmd_vel", self._on_cmd_vel, 10)
            self.create_subscription(Bool, "/usv/safety/emergency", self._on_emergency, 10)
            self.create_subscription(Bool, "/usv/comms/gcs_heartbeat", self._on_gcs_hb, 10)

            self.mavros_cmd_pub = self.create_publisher(
                TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 10
            )
            self.status_pub = self.create_publisher(String, "/usv/ardupilot/bridge_status", 10)
            self.heartbeat_pub = self.create_publisher(Bool, "/usv/ardupilot/heartbeat_ok", 10)
            self.set_mode_client = self.create_client(SetMode, "/mavros/set_mode")

            rate_hz = max(1.0, float(self.get_parameter("control_rate_hz").value))
            self.create_timer(1.0 / rate_hz, self._control_tick)
            self.get_logger().info("ArduPilot frontseat-backseat bridge started.")

        def _on_mavros_state(self, msg: State) -> None:
            self.frontseat = FrontseatState(
                connected=bool(msg.connected),
                armed=bool(msg.armed),
                mode=str(msg.mode),
            )

        def _on_cmd_vel(self, msg: TwistStamped) -> None:
            self.desired_cmd = (float(msg.twist.linear.x), float(msg.twist.angular.z))
            self.last_cmd_time = self.get_clock().now()

        def _on_emergency(self, msg: Bool) -> None:
            self.emergency_active = bool(msg.data)

        def _on_gcs_hb(self, msg: Bool) -> None:
            if msg.data:
                self.last_gcs_time = self.get_clock().now()

        def _request_mode(self, mode_name: str) -> None:
            now = self.get_clock().now()
            if (now - self.last_mode_req_time).nanoseconds < 1_000_000_000:
                return
            if not self.set_mode_client.service_is_ready():
                return
            req = SetMode.Request()
            req.custom_mode = mode_name
            self.set_mode_client.call_async(req)
            self.last_mode_req_time = now
            self.get_logger().warn(f"Requesting frontseat mode transition -> {mode_name}")

        def _control_tick(self) -> None:
            now = self.get_clock().now()
            cmd_age = (now - self.last_cmd_time).nanoseconds / 1e9
            comms_age = (now - self.last_gcs_time).nanoseconds / 1e9

            out = self.arbitrator.arbitrate(
                frontseat=self.frontseat,
                desired_surge_mps=self.desired_cmd[0],
                desired_yaw_rate_rps=self.desired_cmd[1],
                cmd_age_sec=cmd_age,
                comms_age_sec=comms_age,
                emergency_active=self.emergency_active,
            )

            if out.requested_mode:
                self._request_mode(out.requested_mode)

            hb = Bool()
            hb.data = self.frontseat.connected and not self.emergency_active
            self.heartbeat_pub.publish(hb)

            st = String()
            st.data = f"mode={self.frontseat.mode} armed={self.frontseat.armed} status={out.reason}"
            self.status_pub.publish(st)

            if out.permitted or out.reason in ("EMERGENCY_STOP", "BACKSEAT_CMD_STALE"):
                cmd = TwistStamped()
                cmd.header.stamp = now.to_msg()
                cmd.header.frame_id = "base_link"
                cmd.twist.linear.x = out.linear_x
                cmd.twist.angular.z = out.angular_z
                self.mavros_cmd_pub.publish(cmd)

    rclpy.init()
    node = ArduPilotBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    _run_ros2_node()


if __name__ == "__main__":
    main()
