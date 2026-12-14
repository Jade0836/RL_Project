#!/usr/bin/env python3
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class KukaCamHud(Node):
    def __init__(self):
        super().__init__('kuka_cam_hud')
        self.declare_parameter('clearance_threshold', 0.10)
        self.threshold = float(self.get_parameter('clearance_threshold').value)

        self.bridge = CvBridge()
        self.phase = 'IDLE'
        self.dose = 0.0
        self.peak = 0.0
        self.progress = 0

        self.create_subscription(String, '/rad_check/scan_status', self.status_cb, 10)
        self.create_subscription(Image, '/kuka/scan_camera/image_raw', self.image_cb, 10)
        self.pub = self.create_publisher(Image, '/kuka/scan_camera/debug_image', 10)

    def status_cb(self, msg):
        parts = msg.data.split('|')
        if len(parts) == 4:
            self.phase = parts[0]
            try:
                self.dose = float(parts[1])
                self.peak = float(parts[2])
                self.progress = int(parts[3])
            except ValueError:
                pass

    def image_cb(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        h, w = frame.shape[:2]
        cx, cy = w // 2, h // 2

        cv2.line(frame, (cx - 14, cy), (cx + 14, cy), (0, 255, 255), 1)
        cv2.line(frame, (cx, cy - 14), (cx, cy + 14), (0, 255, 255), 1)
        cv2.circle(frame, (cx, cy), 22, (0, 255, 255), 1)

        cv2.rectangle(frame, (0, 0), (w, 38), (20, 20, 20), -1)
        color = (0, 230, 0) if self.peak < self.threshold else (0, 0, 255)
        cv2.putText(frame, f'PHASE: {self.phase}', (6, 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        cv2.putText(frame, f'DOSE: {self.dose:.3f} uSv/h  PEAK: {self.peak:.3f}', (6, 31),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

        cv2.rectangle(frame, (6, h - 16), (w - 6, h - 6), (60, 60, 60), -1)
        bar_w = int((w - 12) * max(0, min(100, self.progress)) / 100.0)
        cv2.rectangle(frame, (6, h - 16), (6 + bar_w, h - 6), color, -1)

        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.pub.publish(out)


def main():
    rclpy.init()
    node = KukaCamHud()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
