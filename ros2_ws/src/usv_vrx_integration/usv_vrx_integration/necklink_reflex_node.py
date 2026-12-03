"""NeckLink Whole-CNS Looming Reflex & Shore OCS Cauchy FEC Telemetry Node.

Provides `NeckLinkBridgeCore` (pure Python, testable offline without ROS 2) and
`NeckLinkReflexNode` (ROS 2 Jazzy node) wrapping `necklink_cns` (`NeckLinkCNS`
+ `NeckLinkROS2Adapter`) and `pynltp` (`ReedSolomonGF256Codec` GF(2^8) Cauchy
FEC + ChaCha20-Poly1305 AEAD framing).
"""

from __future__ import annotations

import json
import math
import time
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

try:
    import necklink_cns
    from necklink_cns import NeckLinkCNS, NeckLinkROS2Adapter
except ImportError:  # pragma: no cover - optional runtime dependency
    necklink_cns = None
    NeckLinkCNS = None
    NeckLinkROS2Adapter = None

try:
    import nltp
    from nltp import (
        AEADCipherContext,
        ReedSolomonGF256Codec,
        generate_nltp_key,
        pack_nltp_frame,
    )
except ImportError:  # pragma: no cover - optional runtime dependency
    nltp = None
    AEADCipherContext = None
    ReedSolomonGF256Codec = None
    generate_nltp_key = None
    pack_nltp_frame = None


class NeckLinkBridgeCore:
    """Pure-Python wrapper around `NeckLinkCNS`, `NeckLinkROS2Adapter`, and `pynltp`."""

    def __init__(
        self,
        vehicle: str = "usv_t200",
        grid_size: int = 32,
        connectome_weights: str = "banc_v888",
        loom_override_threshold: float = 0.75,
        max_linear_m_s: float = 2.5,
        max_yaw_rad_s: float = 0.65,
        enable_nltp: bool = True,
        fec_drop_rate: float = 0.15,
        seed: int = 42,
    ) -> None:
        if NeckLinkCNS is None or NeckLinkROS2Adapter is None:
            raise RuntimeError(
                "necklink_cns >= 3.0.1 is required. Install with: pip install necklink-cns>=3.0.1"
            )

        self.vehicle = vehicle
        self.grid_size = int(grid_size)
        self.connectome_weights = connectome_weights
        self.loom_override_threshold = float(loom_override_threshold)
        self.enable_nltp = bool(enable_nltp and nltp is not None)
        self.fec_drop_rate = max(0.0, min(0.5, float(fec_drop_rate)))

        self.cns = NeckLinkCNS(
            vehicle=self.vehicle,
            grid_size=self.grid_size,
            connectome_weights=self.connectome_weights,
            seed=seed,
        )
        self.adapter = NeckLinkROS2Adapter(
            self.cns,
            max_linear_m_s=float(max_linear_m_s),
            max_yaw_rad_s=float(max_yaw_rad_s),
        )

        self._telemetry_history: List[List[float]] = []
        self._aead = (
            AEADCipherContext(generate_nltp_key())
            if (self.enable_nltp and AEADCipherContext is not None and generate_nltp_key is not None)
            else None
        )
        self._fec_rng = np.random.default_rng(seed)
        self._fec_codec = (
            ReedSolomonGF256Codec(
                n_channels=4,
                obs_mean=np.array([0.3, 0.2, 0.0, 15.0], dtype=np.float64),
                obs_std=np.array([0.4, 0.3, 2.0, 20.0], dtype=np.float64),
                k_data=8,
                m_parity=4,
            )
            if (self.enable_nltp and ReedSolomonGF256Codec is not None)
            else None
        )
        self._nltp_packets_sent = 0
        self._nltp_packets_recovered = 0

    @staticmethod
    def downsample_image_to_gray32(img_array: np.ndarray, grid_size: int = 32) -> np.ndarray:
        """Convert HxW or HxWxC uint8/float image into normalized `(grid_size, grid_size)` float64."""
        arr = np.asarray(img_array)
        if arr.ndim == 3:
            if arr.shape[2] >= 3:
                gray = 0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2]
            else:
                gray = arr[:, :, 0]
        elif arr.ndim == 2:
            gray = arr.astype(np.float64)
        else:
            raise ValueError(f"Expected 2D or 3D image array, got shape {arr.shape}")

        if arr.dtype == np.uint8 or float(np.max(gray)) > 1.5:
            gray = gray.astype(np.float64) / 255.0
        else:
            gray = gray.astype(np.float64)

        h, w = gray.shape
        if h == grid_size and w == grid_size:
            return np.clip(gray, 0.0, 1.0)

        y_idx = np.linspace(0, h - 1, grid_size).astype(int)
        x_idx = np.linspace(0, w - 1, grid_size).astype(int)
        return np.clip(gray[np.ix_(y_idx, x_idx)], 0.0, 1.0)

    def update_imu(self, gyro_xyz: Sequence[float], accel_xyz: Sequence[float]) -> None:
        self.adapter.on_imu(
            np.asarray(gyro_xyz, dtype=np.float64).reshape(3),
            np.asarray(accel_xyz, dtype=np.float64).reshape(3),
        )

    def _evaluate_nltp_telemetry(self, wire_4b: bytes, vec4: List[float]) -> tuple[float, int]:
        if not self.enable_nltp or self._fec_codec is None:
            return 0.0, 0

        self._telemetry_history.append(vec4)
        if len(self._telemetry_history) > 64:
            self._telemetry_history = self._telemetry_history[-64:]

        frame_bytes = 0
        if pack_nltp_frame is not None:
            pkt = pack_nltp_frame(pkt_type=1, conn_id=1, payload=wire_4b, aead=self._aead)
            frame_bytes = len(pkt)

        # Evaluate GF(2^8) Cauchy RS(12,8) recovery over recent 8-frame block
        window = np.asarray(self._telemetry_history[-8:], dtype=np.float64)
        if window.shape[0] < 8:
            pad = np.repeat(window[-1:], 8 - window.shape[0], axis=0)
            block = np.vstack([window, pad])
        else:
            block = window

        dropped = self._fec_rng.random(12) < self.fec_drop_rate
        rx, _, tx_pkts = self._fec_codec.run_stream(block, dropped)
        self._nltp_packets_sent += tx_pkts

        # Systematic RS(12,8) recovers 100% of block frames whenever <=4 of 12 packets drop
        err = np.max(np.abs(rx - block), axis=1)
        recovered_frames = int(np.sum(err < 0.75))
        # Scale to transmitted block packets or report per-frame FEC recovery percentage
        if int(np.sum(~dropped)) >= 8:
            self._nltp_packets_recovered += tx_pkts
        else:
            self._nltp_packets_recovered += int(round(tx_pkts * (recovered_frames / 8.0)))

        rx_pct = 100.0 * self._nltp_packets_recovered / max(1, self._nltp_packets_sent)
        return rx_pct, frame_bytes

    def step(
        self,
        frame_2d: Optional[np.ndarray] = None,
        speed_m_s: float = 0.0,
        dt: float = 0.05,
    ) -> Dict[str, Any]:
        gray_frame: Optional[np.ndarray] = None
        if frame_2d is not None:
            gray_frame = self.downsample_image_to_gray32(frame_2d, self.grid_size)

        res = self.adapter.step_camera(
            frame_2d=gray_frame,
            speed_m_s=float(speed_m_s),
            dt=max(1e-3, float(dt)),
        )
        out = res["cns_output"]
        twist = res["twist"]

        vec4 = [
            float(out.loom_score),
            float(out.thin_loom_score),
            float(out.heading_rad),
            float(out.home_distance_m),
        ]
        nltp_fec_rx_pct, nltp_frame_bytes = self._evaluate_nltp_telemetry(
            out.cervical_wire_4b, vec4
        )

        weights_label = (
            self.connectome_weights
            if isinstance(self.connectome_weights, str)
            else "custom"
        )
        status = {
            "mode": str(out.descending.behavior_mode),
            "loom_score": round(float(out.loom_score), 4),
            "thin_loom_score": round(float(out.thin_loom_score), 4),
            "heading_rad": round(float(out.heading_rad), 4),
            "home_distance_m": round(float(out.home_distance_m), 3),
            "novelty": round(float(out.novelty_score), 4),
            "cord_min_health": round(float(out.cord_min_health), 3),
            "cervical_wire_hex": out.cervical_wire_4b.hex(),
            "mavlink_v2_bytes": int(len(out.mavlink_manual_pkt)),
            "connectome_weights": weights_label,
            "nltp_fec_rx_pct": round(float(nltp_fec_rx_pct), 2),
        }
        loom_override = float(out.loom_score) >= self.loom_override_threshold

        return {
            "status": status,
            "status_json": json.dumps(status),
            "heading_rad": float(out.heading_rad),
            "loom_override": loom_override,
            "twist": twist,
            "nltp_frame_bytes": nltp_frame_bytes,
            "cns_output": out,
        }


def _decode_ros_image(msg: Any) -> Optional[np.ndarray]:
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    if h <= 0 or w <= 0 or not msg.data:
        return None
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("rgb8", "bgr8") and buf.size >= h * step and step >= w * 3:
        arr = buf[: h * step].reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        return arr[:, :, ::-1] if enc == "bgr8" else arr
    if enc in ("rgba8", "bgra8") and buf.size >= h * step and step >= w * 4:
        arr = buf[: h * step].reshape(h, step)[:, : w * 4].reshape(h, w, 4)
        return arr[:, :, [2, 1, 0]] if enc == "bgra8" else arr[:, :, :3]
    if enc == "mono8" and buf.size >= h * step and step >= w:
        return buf[: h * step].reshape(h, step)[:, :w]
    return None


def _run_ros2_node() -> None:
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, Imu
    from std_msgs.msg import Float32, String

    class NeckLinkReflexNode(Node):
        def __init__(self) -> None:
            super().__init__("necklink_reflex_node")
            self.declare_parameter("vehicle", "usv_t200")
            self.declare_parameter("grid_size", 32)
            self.declare_parameter("connectome_weights", "banc_v888")
            self.declare_parameter("loom_override_threshold", 0.75)
            self.declare_parameter("max_linear_m_s", 2.5)
            self.declare_parameter("max_yaw_rad_s", 0.65)
            self.declare_parameter("fec_drop_rate", 0.15)

            self.core = NeckLinkBridgeCore(
                vehicle=str(self.get_parameter("vehicle").value),
                grid_size=int(self.get_parameter("grid_size").value),
                connectome_weights=str(self.get_parameter("connectome_weights").value),
                loom_override_threshold=float(
                    self.get_parameter("loom_override_threshold").value
                ),
                max_linear_m_s=float(self.get_parameter("max_linear_m_s").value),
                max_yaw_rad_s=float(self.get_parameter("max_yaw_rad_s").value),
                fec_drop_rate=float(self.get_parameter("fec_drop_rate").value),
            )

            self._latest_speed = 0.0
            self._prev_odom_xy: Optional[tuple[float, float, float]] = None
            self._last_step_wall = time.monotonic()
            self._last_cam_wall = 0.0

            sensor_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )

            self.status_pub = self.create_publisher(String, "/usv/necklink/status_json", 10)
            self.heading_pub = self.create_publisher(Float32, "/usv/necklink/heading_rad", 10)
            self.cmd_pub = self.create_publisher(TwistStamped, "/usv/necklink/cmd_vel", 10)

            self.create_subscription(Imu, "/usv/sensors/imu/data", self._on_imu, sensor_qos)
            self.create_subscription(Odometry, "/usv/navigation/odometry", self._on_odom, sensor_qos)
            self.create_subscription(Image, "/usv/sensors/camera/image_raw", self._on_image, sensor_qos)
            self.create_timer(0.1, self._on_heartbeat_timer)

            self.get_logger().info(
                f"NeckLinkReflexNode active (vehicle={self.core.vehicle}, "
                f"weights={self.core.connectome_weights}, threshold={self.core.loom_override_threshold:.2f})"
            )

        def _on_imu(self, msg: Imu) -> None:
            gyro = [
                float(msg.angular_velocity.x),
                float(msg.angular_velocity.y),
                float(msg.angular_velocity.z),
            ]
            accel = [
                float(msg.linear_acceleration.x),
                float(msg.linear_acceleration.y),
                float(msg.linear_acceleration.z),
            ]
            self.core.update_imu(gyro, accel)

        def _on_odom(self, msg: Odometry) -> None:
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            spd = math.hypot(vx, vy)
            now_s = time.monotonic()
            if spd < 1e-4 and self._prev_odom_xy is not None:
                px, py, pt = self._prev_odom_xy
                dt = now_s - pt
                if dt > 0.02:
                    spd = math.hypot(
                        float(msg.pose.pose.position.x) - px,
                        float(msg.pose.pose.position.y) - py,
                    ) / dt
            self._prev_odom_xy = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                now_s,
            )
            self._latest_speed = min(10.0, spd)

        def _publish_step(self, frame_2d: Optional[np.ndarray]) -> None:
            now_s = time.monotonic()
            dt = max(0.01, min(0.5, now_s - self._last_step_wall))
            self._last_step_wall = now_s

            res = self.core.step(frame_2d=frame_2d, speed_m_s=self._latest_speed, dt=dt)

            s_msg = String()
            s_msg.data = res["status_json"]
            self.status_pub.publish(s_msg)

            h_msg = Float32()
            h_msg.data = float(res["heading_rad"])
            self.heading_pub.publish(h_msg)

            if res["loom_override"]:
                cmd = TwistStamped()
                cmd.header.stamp = self.get_clock().now().to_msg()
                cmd.header.frame_id = "base_link"
                cmd.twist.linear.x = float(res["twist"].linear_x)
                cmd.twist.angular.z = float(res["twist"].angular_z)
                self.cmd_pub.publish(cmd)

        def _on_image(self, msg: Image) -> None:
            arr = _decode_ros_image(msg)
            if arr is None:
                return
            self._last_cam_wall = time.monotonic()
            self._publish_step(arr)

        def _on_heartbeat_timer(self) -> None:
            # Keep NeckLink compass & telemetry alive even before first camera frame arrives
            if time.monotonic() - self._last_cam_wall > 0.5:
                self._publish_step(None)

    rclpy.init()
    node = NeckLinkReflexNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    _run_ros2_node()


if __name__ == "__main__":
    main()
