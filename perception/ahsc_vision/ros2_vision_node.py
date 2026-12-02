"""ROS 2 Jazzy Marine Perception Bridge for AHSC USV.

Converts optical YOLOv11m detections + COLREGs risk evaluations from
`MarineVisionEngine` into ROS FLU body-frame `usv_msgs/Obstacle` records for
multi-sensor fusion with LiDAR and AIS on `/usv/safety/obstacles`.
"""

from __future__ import annotations

import io
import math
from typing import Any, Dict, List

from .colregs_risk import resolve_target_category


def detection_to_body_obstacle(det: Dict[str, Any]) -> Dict[str, Any]:
    """Convert a vision detection dict into a body-frame (`base_link` FLU) obstacle payload.

    Optical bearing convention in `vision.py`:
      - 0 deg   = Dead ahead (+X bow)
      - +deg    = Starboard  (-Y in ROS FLU)
      - -deg    = Port       (+Y in ROS FLU)
    """
    range_m = float(det.get("est_range_m", 150.0))
    bearing_rad = math.radians(float(det.get("bearing_deg", 0.0)))
    x_fwd = range_m * math.cos(bearing_rad)
    y_port = -range_m * math.sin(bearing_rad)

    cls_name = str(det.get("class_name", "surface_obstacle"))
    category = resolve_target_category(cls_name)
    is_moving = category in ("commercial_ship", "motor_craft", "sailing_vessel", "rescue_board")

    # Normalize risk score [0..100] -> [0.0..1.0] for `usv_msgs/Obstacle.risk_level`
    risk_score = float(det.get("risk_score", 0.0))
    risk_norm = max(0.0, min(1.0, risk_score / 100.0))

    return {
        "id": int(det.get("id", 0)),
        "type": cls_name,
        "category": category,
        "x": round(x_fwd, 2),
        "y": round(y_port, 2),
        "z": 0.0,
        "velocity_x": 0.0,
        "velocity_y": 0.0,
        "size_x": 4.0 if is_moving else 1.5,
        "size_y": 2.5 if is_moving else 1.5,
        "size_z": 2.0,
        "cpa": float(det.get("cpa_estimate_m", range_m)),
        "tcpa": float(det.get("tcpa_estimate_s", 0.0)),
        "risk_level": round(risk_norm, 3),
        "colregs_situation": str(det.get("colregs_rule", "NOMINAL")),
        "is_moving": is_moving,
    }


def detections_to_obstacle_list(result: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Map an entire `MarineVisionEngine.run_detection()` payload to body-frame obstacles."""
    return [detection_to_body_obstacle(d) for d in result.get("detections", [])]


def _run_ros2_vision_node() -> None:
    import numpy as np
    from PIL import Image as PILImage
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from usv_msgs.msg import Obstacle, ObstacleArray

    from .vision import MarineVisionEngine

    class MarineVisionRosNode(Node):
        def __init__(self) -> None:
            super().__init__("marine_vision_node")
            self.declare_parameter("mode", "colregs")
            self.declare_parameter("conf", 0.30)
            self.declare_parameter("camera_topic", "/usv/sensors/camera/image_raw")
            self.mode = str(self.get_parameter("mode").value)
            self.conf = float(self.get_parameter("conf").value)
            self.engine = MarineVisionEngine()

            cam_topic = str(self.get_parameter("camera_topic").value)
            self.create_subscription(Image, cam_topic, self._on_image, 5)
            self.obs_pub = self.create_publisher(ObstacleArray, "/usv/vision/obstacles", 10)
            self.get_logger().info(f"MarineVisionRosNode active (mode={self.mode}, topic={cam_topic})")

        def _on_image(self, msg: Image) -> None:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            channels = max(1, len(arr) // max(1, msg.height * msg.width))
            rgb = arr.reshape((msg.height, msg.width, channels))[:, :, :3]
            buf = io.BytesIO()
            PILImage.fromarray(rgb).save(buf, format="JPEG", quality=85)

            result = self.engine.run_detection(buf.getvalue(), mode=self.mode, conf=self.conf)
            payloads = detections_to_obstacle_list(result)

            out = ObstacleArray()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = "base_link"
            for p in payloads:
                obs = Obstacle()
                obs.header = out.header
                obs.id = p["id"]
                obs.type = p["type"]
                obs.x = p["x"]
                obs.y = p["y"]
                obs.z = p["z"]
                obs.velocity_x = p["velocity_x"]
                obs.velocity_y = p["velocity_y"]
                obs.size_x = p["size_x"]
                obs.size_y = p["size_y"]
                obs.size_z = p["size_z"]
                obs.cpa = p["cpa"]
                obs.tcpa = p["tcpa"]
                obs.risk_level = float(p["risk_level"])
                obs.colregs_situation = p["colregs_situation"]
                obs.is_moving = bool(p["is_moving"])
                out.obstacles.append(obs)
            self.obs_pub.publish(out)

    rclpy.init()
    node = MarineVisionRosNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    _run_ros2_vision_node()


if __name__ == "__main__":
    main()
