"""Virtual RobotX (VRX) <-> AHSC ROS 2 Topic Bridge & Differential Thrust Mixer.

Bridges Gazebo/VRX WAM-V topics into the unified `/usv/*` namespace so the exact
same EKF localization, survey line follower, COLREGs obstacle avoidance, marine
vision, and safety monitor nodes run unmodified against VRX wave/wind physics.

Pure-Python `DifferentialThrustMixer` converts body-frame `(surge_mps, yaw_rps)`
into port/starboard thruster forces with deadband, slew-rate limiting, and
symmetric saturation for twin-pod differential steering (no rudders).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class MixerConfig:
    """Twin rim-drive / WAM-V differential propulsion mixing parameters."""

    max_thrust_n: float = 1000.0         # Maximum forward thrust per thruster (N)
    max_reverse_n: float = 500.0         # Maximum reverse thrust per thruster (N)
    surge_gain: float = 240.0            # N per m/s surge demand
    yaw_gain: float = 420.0              # N per rad/s yaw demand
    deadband_n: float = 5.0              # Zero out micro-chatter below deadband
    max_slew_n_per_sec: float = 1200.0   # Rate limit to protect ESCs & acoustic SNR


class DifferentialThrustMixer:
    """Differential twin-pod thruster mixer with slew-rate limiting."""

    def __init__(self, config: Optional[MixerConfig] = None) -> None:
        self.config = config or MixerConfig()
        self._last_port = 0.0
        self._last_stbd = 0.0

    def reset(self) -> None:
        self._last_port = 0.0
        self._last_stbd = 0.0

    def _saturate(self, thrust: float) -> float:
        if abs(thrust) < self.config.deadband_n:
            return 0.0
        return max(-self.config.max_reverse_n, min(self.config.max_thrust_n, thrust))

    def _slew(self, target: float, previous: float, dt_sec: float) -> float:
        if dt_sec <= 0.0:
            return target
        max_delta = self.config.max_slew_n_per_sec * dt_sec
        delta = max(-max_delta, min(max_delta, target - previous))
        return previous + delta

    def mix(
        self,
        surge_mps: float,
        yaw_rate_rps: float,
        dt_sec: float = 0.05,
        emergency_stop: bool = False,
    ) -> Tuple[float, float]:
        """Compute `(port_thrust_n, stbd_thrust_n)` using ROS ENU convention (+yaw = CCW/port turn)."""
        if emergency_stop:
            self._last_port = 0.0
            self._last_stbd = 0.0
            return 0.0, 0.0

        cfg = self.config
        base = surge_mps * cfg.surge_gain
        diff = yaw_rate_rps * cfg.yaw_gain

        # Positive yaw (CCW / turn to port) -> starboard thrusts more than port
        raw_port = self._saturate(base - diff)
        raw_stbd = self._saturate(base + diff)

        port = self._slew(raw_port, self._last_port, dt_sec)
        stbd = self._slew(raw_stbd, self._last_stbd, dt_sec)
        self._last_port = port
        self._last_stbd = stbd
        return round(port, 3), round(stbd, 3)


def _run_ros2_node() -> None:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2
    from std_msgs.msg import Bool, Float64

    class VrxTopicBridgeNode(Node):
        def __init__(self) -> None:
            super().__init__("vrx_topic_bridge_node")
            self.declare_parameter("use_direct_thrusters", True)
            self.use_direct = bool(self.get_parameter("use_direct_thrusters").value)
            self.mixer = DifferentialThrustMixer()
            self.emergency = False
            self.last_time = self.get_clock().now()

            # Sensor relays: VRX WAM-V -> AHSC `/usv/sensors/*`
            self.gps_pub = self.create_publisher(NavSatFix, "/usv/sensors/gps/fix", 10)
            self.imu_pub = self.create_publisher(Imu, "/usv/sensors/imu/data", 10)
            self.lidar_pub = self.create_publisher(PointCloud2, "/usv/sensors/lidar/points", 10)
            self.cam_pub = self.create_publisher(Image, "/usv/sensors/camera/image_raw", 10)

            self.create_subscription(NavSatFix, "/wamv/sensors/gps/gps/fix", self.gps_pub.publish, 10)
            self.create_subscription(Imu, "/wamv/sensors/imu/imu/data", self.imu_pub.publish, 10)
            self.create_subscription(
                PointCloud2, "/wamv/sensors/lidars/lidar_wamv_sensor/points", self.lidar_pub.publish, 10
            )
            self.create_subscription(
                Image, "/wamv/sensors/cameras/front_left_camera_sensor/image_raw", self.cam_pub.publish, 10
            )

            # Actuation relay: AHSC `/usv/control/cmd_vel` -> VRX twin thrusters (when not using ArduPilot SITL JSON)
            self.port_pub = self.create_publisher(Float64, "/wamv/thrusters/left/thrust", 10)
            self.stbd_pub = self.create_publisher(Float64, "/wamv/thrusters/right/thrust", 10)
            self.create_subscription(Bool, "/usv/safety/emergency", self._on_emergency, 10)
            self.create_subscription(TwistStamped, "/usv/control/cmd_vel", self._on_cmd_vel, 10)
            self.get_logger().info("VRX <-> AHSC topic bridge active.")

        def _on_emergency(self, msg: Bool) -> None:
            self.emergency = bool(msg.data)
            if self.emergency and self.use_direct:
                self._publish_thrusters(0.0, 0.0)

        def _publish_thrusters(self, port_n: float, stbd_n: float) -> None:
            p = Float64()
            p.data = port_n
            s = Float64()
            s.data = stbd_n
            self.port_pub.publish(p)
            self.stbd_pub.publish(s)

        def _on_cmd_vel(self, msg: TwistStamped) -> None:
            if not self.use_direct:
                return
            now = self.get_clock().now()
            dt = max(0.005, min(0.5, (now - self.last_time).nanoseconds / 1e9))
            self.last_time = now
            port_n, stbd_n = self.mixer.mix(
                surge_mps=float(msg.twist.linear.x),
                yaw_rate_rps=float(msg.twist.angular.z),
                dt_sec=dt,
                emergency_stop=self.emergency,
            )
            self._publish_thrusters(port_n, stbd_n)

    rclpy.init()
    node = VrxTopicBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    _run_ros2_node()


if __name__ == "__main__":
    main()
