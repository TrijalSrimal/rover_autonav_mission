"""Hybrid detection node for SAR mission.

- ArUco marker detection -> publishes ARUCO
- YOLO object detection -> publishes MALLET / BOTTLE

Output contract is compatible with mission_state_machine `/detection` topic.
"""

from __future__ import annotations

import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from ultralytics import YOLO
except ImportError:  # pragma: no cover - dependency optional at runtime
    YOLO = None


class DetectorNode(Node):
    """Camera perception node publishing mission-compatible detections."""

    YOLO_CLASS_MAP: Dict[str, str] = {
        'MALLET': 'MALLET',
        'HAMMER': 'MALLET',
        'WATER_BOTTLE': 'BOTTLE',
        'WATER BOTTLE': 'BOTTLE',
        'BOTTLE': 'BOTTLE',
    }

    ARUCO_DICTS = {
        'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
        'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
        'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
    }

    def __init__(self) -> None:
        super().__init__('camera_detector')

        self.declare_parameter('camera_topic', '/zed/zed_node/left/image_rect_color')
        self.declare_parameter('detection_topic', '/detection')
        self.declare_parameter('status_topic', '/perception_status')
        self.declare_parameter('model_path', 'src/eugene_cv_codes/models/best.pt')
        self.declare_parameter('confidence_threshold', 0.80)
        self.declare_parameter('detection_cooldown_sec', 1.5)
        self.declare_parameter('max_frame_rate', 10.0)
        self.declare_parameter('enable_aruco', True)
        self.declare_parameter('enable_yolo', True)
        self.declare_parameter('aruco_dictionary', 'DICT_4X4_50')

        self.camera_topic: str = self.get_parameter('camera_topic').value
        self.detection_topic: str = self.get_parameter('detection_topic').value
        self.status_topic: str = self.get_parameter('status_topic').value
        self.model_path: str = self.get_parameter('model_path').value
        self.conf_threshold: float = float(self.get_parameter('confidence_threshold').value)
        self.cooldown_sec: float = float(self.get_parameter('detection_cooldown_sec').value)
        self.max_frame_rate: float = float(self.get_parameter('max_frame_rate').value)
        self.enable_aruco: bool = bool(self.get_parameter('enable_aruco').value)
        self.enable_yolo: bool = bool(self.get_parameter('enable_yolo').value)
        self.aruco_dictionary: str = self.get_parameter('aruco_dictionary').value

        self.bridge = CvBridge()
        self.last_processed_time = 0.0
        self.last_detection_time = 0.0
        self.last_detection_label = 'NONE'
        self.last_detection_conf = 0.0
        self.frames_seen = 0
        self.frames_dropped = 0

        self.detection_pub = self.create_publisher(String, self.detection_topic, 10)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)

        self.image_sub = self.create_subscription(
            Image,
            self.camera_topic,
            self.image_callback,
            10,
        )

        self.yolo_model = None
        if self.enable_yolo:
            self._load_yolo_model()

        self.aruco_detector = None
        self.aruco_dictionary_obj = None
        self.aruco_parameters = None
        if self.enable_aruco:
            self._init_aruco_detector()

        self.status_timer = self.create_timer(1.0, self.publish_status)

        self.get_logger().info(
            f'Detector ready. topic={self.camera_topic}, yolo={self.enable_yolo}, aruco={self.enable_aruco}'
        )

    def _load_yolo_model(self) -> None:
        if YOLO is None:
            self.get_logger().error('Ultralytics is not installed, disabling YOLO detection.')
            self.enable_yolo = False
            return

        try:
            self.yolo_model = YOLO(self.model_path)
            self.get_logger().info(f'Loaded YOLO model from {self.model_path}')
        except Exception as exc:
            self.get_logger().error(f'Failed to load YOLO model: {exc}')
            self.enable_yolo = False

    def _init_aruco_detector(self) -> None:
        if not hasattr(cv2, 'aruco'):
            self.get_logger().error('OpenCV aruco module not available, disabling ARUCO detection.')
            self.enable_aruco = False
            return

        dict_id = self.ARUCO_DICTS.get(self.aruco_dictionary, cv2.aruco.DICT_4X4_50)
        dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            parameters = cv2.aruco.DetectorParameters()
        else:
            parameters = cv2.aruco.DetectorParameters_create()

        self.aruco_dictionary_obj = dictionary
        self.aruco_parameters = parameters

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.aruco_detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        else:
            self.aruco_detector = None

    def image_callback(self, msg: Image) -> None:
        now = time.time()
        min_period = 1.0 / max(self.max_frame_rate, 1.0)
        if (now - self.last_processed_time) < min_period:
            self.frames_dropped += 1
            return

        self.last_processed_time = now
        self.frames_seen += 1

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warn(f'cv_bridge conversion failed: {exc}')
            return

        detection = self.detect_frame(frame)
        if detection is None:
            return

        label, confidence, source = detection
        if not self._cooldown_ready(label, now):
            return

        self.publish_detection(label, confidence, source)

    def detect_frame(self, frame: np.ndarray) -> Optional[Tuple[str, float, str]]:
        aruco_hit = self.detect_aruco(frame)
        if aruco_hit is not None:
            return aruco_hit

        yolo_hit = self.detect_yolo(frame)
        if yolo_hit is not None:
            return yolo_hit

        return None

    def detect_aruco(self, frame: np.ndarray) -> Optional[Tuple[str, float, str]]:
        if not self.enable_aruco:
            return None

        if self.aruco_detector is not None:
            corners, ids, _ = self.aruco_detector.detectMarkers(frame)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                frame,
                self.aruco_dictionary_obj,
                parameters=self.aruco_parameters,
            )
        if ids is None or len(corners) == 0:
            return None

        return ('ARUCO', 1.0, 'aruco')

    def detect_yolo(self, frame: np.ndarray) -> Optional[Tuple[str, float, str]]:
        if not self.enable_yolo or self.yolo_model is None:
            return None

        try:
            results = self.yolo_model.predict(frame, conf=self.conf_threshold, verbose=False)
        except Exception as exc:
            self.get_logger().warn(f'YOLO inference failed: {exc}')
            return None

        best_label = None
        best_conf = 0.0

        for result in results:
            names = getattr(result, 'names', {})
            boxes = getattr(result, 'boxes', None)
            if boxes is None:
                continue

            for box in boxes:
                conf = float(box.conf[0].item())
                cls_idx = int(box.cls[0].item())
                raw_name = str(names.get(cls_idx, cls_idx)).upper().replace('-', '_')
                mapped = self.YOLO_CLASS_MAP.get(raw_name)
                if mapped is None:
                    continue
                if conf > best_conf:
                    best_conf = conf
                    best_label = mapped

        if best_label is None:
            return None

        return (best_label, best_conf, 'yolo')

    def _cooldown_ready(self, label: str, now: float) -> bool:
        if label != self.last_detection_label:
            return True
        return (now - self.last_detection_time) >= self.cooldown_sec

    def publish_detection(self, label: str, confidence: float, source: str) -> None:
        self.last_detection_time = time.time()
        self.last_detection_label = label
        self.last_detection_conf = confidence

        msg = String()
        msg.data = label
        self.detection_pub.publish(msg)

        self.get_logger().info(
            f'Detection published: label={label}, conf={confidence:.2f}, source={source}'
        )

    def publish_status(self) -> None:
        status = String()
        status.data = (
            f'frames_seen={self.frames_seen} frames_dropped={self.frames_dropped} '
            f'last_label={self.last_detection_label} last_conf={self.last_detection_conf:.2f} '
            f'camera_topic={self.camera_topic}'
        )
        self.status_pub.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
