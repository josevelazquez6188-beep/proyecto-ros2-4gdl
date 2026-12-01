import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster

try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False


class VisionPerceptionNode(Node):
    def __init__(self):
        super().__init__('vision_perception_node')
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)

        self.declare_parameter('use_ai', True)
        self.use_ai = self.get_parameter('use_ai').value

        if self.use_ai and YOLO_AVAILABLE:
            self.model = YOLO('yolov8n.pt')
            self.get_logger().info('Modo IA (YOLOv8) activado.')
        else:
            self.model = None
            self.get_logger().info('Modo Visión Clásica (OpenCV HSV) activado.')

        self.sub_img = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.pub_detection = self.create_publisher(
            String, '/vision/detected_object', 10)
        self.pub_debug = self.create_publisher(
            Image, '/vision/debug_image', 10)

        self.camera_height = 0.90
        self.fx = 554.25
        self.fy = 554.25
        self.cx = 320.0
        self.cy = 240.0

    def detect_classical_hsv(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        color_ranges = {
            'rojo': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))],
            'verde': [((36, 100, 70), (86, 255, 255))],
            'azul': [((94, 100, 70), (126, 255, 255))]
        }

        detections = []
        for color_name, ranges in color_ranges.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for (lower, upper) in ranges:
                mask |= cv2.inRange(hsv, np.array(lower), np.array(upper))

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                if cv2.contourArea(cnt) > 400:
                    x, y, w, h = cv2.boundingRect(cnt)
                    u, v = x + w / 2.0, y + h / 2.0
                    detections.append((color_name, u, v, (x, y, w, h)))
        return detections

    def detect_ai_yolo(self, frame):
        results = self.model(frame, verbose=False)
        detections = []
        for r in results:
            for box in r.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                roi = frame[max(0, y1):max(1, y2), max(0, x1):max(1, x2)]
                if roi.size == 0:
                    continue
                mean_bgr = roi.mean(axis=(0, 1))
                idx = int(np.argmax(mean_bgr))
                color_name = ['azul', 'verde', 'rojo'][idx]
                detections.append((color_name, u, v, (x1, y1, x2 - x1, y2 - y1)))
        return detections

    def pixel_to_world(self, u, v):
        x_cam = (u - self.cx) * self.camera_height / self.fx
        y_cam = (v - self.cy) * self.camera_height / self.fy
        x_world = 0.35 - y_cam
        y_world = 0.0 - x_cam
        z_world = 0.78
        return x_world, y_world, z_world

    def image_callback(self, msg):
        t0 = time.perf_counter()
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        if self.use_ai and self.model is not None:
            detections = self.detect_ai_yolo(frame)
            method_tag = 'IA_YOLO'
        else:
            detections = self.detect_classical_hsv(frame)
            method_tag = 'CLASICO_HSV'

        infer_ms = (time.perf_counter() - t0) * 1000.0

        if detections:
            color, u, v, (x, y, w, h) = detections[0]
            wx, wy, wz = self.pixel_to_world(u, v)

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'world'
            t.child_frame_id = 'target_object'
            t.transform.translation.x = float(wx)
            t.transform.translation.y = float(wy)
            t.transform.translation.z = float(wz)
            t.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(t)

            out_msg = String()
            out_msg.data = f"{color}|{wx:.3f}|{wy:.3f}|{wz:.3f}|{method_tag}|{infer_ms:.2f}ms"
            self.pub_detection.publish(out_msg)

            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.putText(frame, f"{color} ({infer_ms:.1f}ms)", (x, y - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))


def main(args=None):
    rclpy.init(args=args)
    node = VisionPerceptionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
