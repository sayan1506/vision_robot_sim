#!/usr/bin/env python3
"""
vision_node.py  —  "Jetson Nano" simulation
============================================
Subscribes to the bridged camera topic, converts each frame from BGR
to HSV, counts pixels that fall inside the red and green HSV bands,
and publishes a detection string ("RED" | "GREEN" | "NONE") to the
/color_detection topic.

HSV bands (OpenCV scale: H 0-179, S 0-255, V 0-255)
  Red  : H   0-10  (and 170-179 for the wrap-around),  S 80-255, V 50-255
  Green: H  35-85,                                      S 80-255, V 50-255
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import String

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError


# ─── Tuneable constants ────────────────────────────────────────────────────────

# How many pixels of a colour must be visible to count as "detected"
PIXEL_THRESHOLD = 500

# Red HSV ranges  (two ranges because hue wraps around 0/179)
RED_LOWER_1 = np.array([0,   80,  50], dtype=np.uint8)
RED_UPPER_1 = np.array([10, 255, 255], dtype=np.uint8)
RED_LOWER_2 = np.array([170,  80,  50], dtype=np.uint8)
RED_UPPER_2 = np.array([179, 255, 255], dtype=np.uint8)

# Green HSV range
GREEN_LOWER = np.array([35,  80,  50], dtype=np.uint8)
GREEN_UPPER = np.array([85, 255, 255], dtype=np.uint8)

# ──────────────────────────────────────────────────────────────────────────────


class VisionNode(Node):
    """
    Mimics the OpenCV image-processing pipeline that would run on the
    Jetson Nano in the physical setup.
    """

    def __init__(self):
        super().__init__('vision_node')

        # ── Parameters (override from CLI or launch) ───────────────────────
        self.declare_parameter('pixel_threshold', PIXEL_THRESHOLD)
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('detection_topic', '/color_detection')
        self.declare_parameter('publish_debug_image', True)

        self.pixel_threshold = (
            self.get_parameter('pixel_threshold').get_parameter_value().integer_value
        )
        camera_topic    = self.get_parameter('camera_topic').get_parameter_value().string_value
        detection_topic = self.get_parameter('detection_topic').get_parameter_value().string_value
        self.pub_debug  = (
            self.get_parameter('publish_debug_image').get_parameter_value().bool_value
        )

        # ── CV Bridge ─────────────────────────────────────────────────────
        self.bridge = CvBridge()

        # ── QoS — match the gz_bridge which uses best-effort ──────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ── Subscriber ────────────────────────────────────────────────────
        self.image_sub = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            sensor_qos,
        )

        # ── Publishers ────────────────────────────────────────────────────
        self.detection_pub = self.create_publisher(String, detection_topic, 10)

        if self.pub_debug:
            self.debug_pub = self.create_publisher(Image, '/camera/debug_image', 10)

        # ── State ─────────────────────────────────────────────────────────
        self._last_detection = 'NONE'
        self._frame_count    = 0

        self.get_logger().info(
            f'[VisionNode] Started — camera: {camera_topic} | '
            f'detection: {detection_topic} | '
            f'pixel threshold: {self.pixel_threshold}'
        )

    # ──────────────────────────────────────────────────────────────────────────

    def image_callback(self, msg: Image) -> None:
        """
        Main processing pipeline:
          raw Image → BGR → HSV → mask → pixel count → detection string
        """
        self._frame_count += 1

        # 1. Convert ROS Image → OpenCV BGR
        try:
            bgr_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge conversion failed: {e}')
            return

        # 2. BGR → HSV  (simulates the Jetson Nano colour-space conversion)
        hsv_frame = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2HSV)

        # 3. Build colour masks ────────────────────────────────────────────
        # Red (two ranges to handle hue wrap-around at 0/179)
        red_mask1 = cv2.inRange(hsv_frame, RED_LOWER_1, RED_UPPER_1)
        red_mask2 = cv2.inRange(hsv_frame, RED_LOWER_2, RED_UPPER_2)
        red_mask  = cv2.bitwise_or(red_mask1, red_mask2)

        # Green
        green_mask = cv2.inRange(hsv_frame, GREEN_LOWER, GREEN_UPPER)

        # Optional: apply a small morphological open to reduce noise specks
        kernel = np.ones((3, 3), np.uint8)
        red_mask   = cv2.morphologyEx(red_mask,   cv2.MORPH_OPEN, kernel)
        green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_OPEN, kernel)

        # 4. Pixel counts  (the "counting" step from the project spec)
        red_pixels   = int(cv2.countNonZero(red_mask))
        green_pixels = int(cv2.countNonZero(green_mask))

        # 5. Detection decision  (priority: RED > GREEN > NONE)
        if red_pixels >= self.pixel_threshold:
            detection = 'RED'
        elif green_pixels >= self.pixel_threshold:
            detection = 'GREEN'
        else:
            detection = 'NONE'

        # 6. Publish detection state
        det_msg = String()
        det_msg.data = detection
        self.detection_pub.publish(det_msg)

        # 7. Log only on state change to avoid flooding the terminal
        if detection != self._last_detection:
            self.get_logger().info(
                f'[VisionNode] Detection changed: {self._last_detection} → {detection} '
                f'(red_px={red_pixels}, green_px={green_pixels})'
            )
            self._last_detection = detection

        # 8. (Optional) publish annotated debug image ──────────────────────
        if self.pub_debug:
            self._publish_debug(bgr_frame, red_mask, green_mask,
                                red_pixels, green_pixels, detection)

    # ──────────────────────────────────────────────────────────────────────────

    def _publish_debug(
        self,
        bgr: np.ndarray,
        red_mask: np.ndarray,
        green_mask: np.ndarray,
        red_px: int,
        green_px: int,
        detection: str,
    ) -> None:
        """Overlay detection info on the frame and publish for rqt_image_view."""

        debug = bgr.copy()

        # Coloured overlay for detected pixels
        debug[red_mask   > 0] = [0,   0,   255]   # paint red pixels bright red
        debug[green_mask > 0] = [0,   200,   0]   # paint green pixels bright green

        # Status banner at the top
        colour_map = {'RED': (0, 0, 255), 'GREEN': (0, 200, 0), 'NONE': (200, 200, 200)}
        banner_colour = colour_map[detection]
        cv2.rectangle(debug, (0, 0), (debug.shape[1], 40), banner_colour, -1)
        cv2.putText(
            debug,
            f'DETECTION: {detection}  red={red_px}  green={green_px}',
            (8, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (255, 255, 255),
            2,
        )

        try:
            self.debug_pub.publish(
                self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            )
        except CvBridgeError as e:
            self.get_logger().warning(f'Debug image publish failed: {e}')


# ─── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
