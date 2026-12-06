"""Ball detector node.

Subscribes:  /camera/image_raw   (sensor_msgs/Image)
Publishes:   /ball_position      (geometry_msgs/PointStamped, robot frame, only when seen)
             /vision/debug       (sensor_msgs/Image, camera image with the detection drawn)

Two detectors:
  * "yolo" - Ultralytics YOLO, COCO class 32 ("sports ball"). Used when the
             ultralytics package is installed.
  * "hsv"  - colour threshold + largest round blob. No extra installs, and it
             is what runs in the simulator by default.
The pixel at the centre of the ball is turned into a field position by
intersecting its camera ray with the plane z = ball_radius (camera_model.py).
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Image

from striker_vision.camera_model import Camera

SPORTS_BALL = 32  # COCO class id


def detect_hsv(bgr, lower, upper, min_area=12.0):
    """Return (u, v, radius_px) of the largest ball-coloured blob, or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(lower, np.uint8), np.array(upper, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = max(contours, key=cv2.contourArea, default=None)
    if best is None or cv2.contourArea(best) < min_area:
        return None
    (u, v), r = cv2.minEnclosingCircle(best)
    return float(u), float(v), float(r)


class YoloDetector:
    def __init__(self, weights, conf):
        from ultralytics import YOLO  # optional dependency
        self.model = YOLO(weights)
        self.conf = conf

    def __call__(self, bgr):
        result = self.model.predict(bgr, conf=self.conf, classes=[SPORTS_BALL], verbose=False)[0]
        if len(result.boxes) == 0:
            return None
        box = max(result.boxes, key=lambda b: float(b.conf))
        x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
        return (x1 + x2) / 2, (y1 + y2) / 2, max(x2 - x1, y2 - y1) / 2


class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector')
        p = self.declare_parameter
        self.camera = Camera(
            width=p('camera.width', 320).value,
            height=p('camera.height', 240).value,
            hfov_deg=p('camera.hfov_deg', 70.0).value,
            mount_height=p('camera.mount_height', 0.55).value,
            tilt_deg=p('camera.tilt_deg', 25.0).value,
        )
        self.ball_radius = p('ball_radius', 0.11).value
        self.lower = list(p('hsv_lower', [5, 120, 120]).value)
        self.upper = list(p('hsv_upper', [22, 255, 255]).value)
        backend = p('detector', 'hsv').value

        self.yolo = None
        if backend == 'yolo':
            try:
                self.yolo = YoloDetector(p('yolo_weights', 'yolov8n.pt').value,
                                         p('yolo_conf', 0.35).value)
                self.get_logger().info('Using YOLO ball detector')
            except ImportError:
                self.get_logger().warn('ultralytics is not installed; falling back to HSV')
        if self.yolo is None:
            self.get_logger().info('Using HSV ball detector')

        self.bridge = CvBridge()
        self.pub = self.create_publisher(PointStamped, 'ball_position', 10)
        self.debug_pub = self.create_publisher(Image, 'vision/debug', 2)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, 2)

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        found = self.yolo(bgr) if self.yolo else detect_hsv(bgr, self.lower, self.upper)
        if found is not None:
            u, v, r = found
            ground = self.camera.pixel_to_ground(u, v, plane_z=self.ball_radius)
            if ground is not None:
                out = PointStamped()
                out.header = msg.header
                out.header.frame_id = 'base_link'
                out.point.x, out.point.y = ground
                self.pub.publish(out)
                cv2.circle(bgr, (int(u), int(v)), max(int(r), 2), (255, 0, 255), 2)
                cv2.putText(bgr, f'{ground[0]:.2f}m {ground[1]:+.2f}m', (6, 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        if self.debug_pub.get_subscription_count():
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(bgr, 'bgr8', msg.header))


def main():
    rclpy.init()
    node = BallDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
