#!/usr/bin/env python3
import math
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from rad_check_interfaces.action import ScanRequest


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


class Fra2moMissionNode(Node):
    def __init__(self):
        super().__init__('fra2mo_mission_node')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('max_retries', 1)
        self.max_retries = int(self.get_parameter('max_retries').value)

        self.fx = 190.68
        self.fy = 190.68
        self.cx = 160.0
        self.cy = 120.0
        self.cam_height = 0.1507
        self.cam_pitch = 0.12

        self.bridge = CvBridge()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_pub = self.create_publisher(Image, '/fra2mo/camera/debug_image', 10)

        self.create_subscription(CameraInfo, '/fra2mo/camera/camera_info', self.cam_info_cb, 10)
        self.create_subscription(LaserScan, '/lidar', self.lidar_cb, 10)
        self.create_subscription(Image, '/fra2mo/camera/image_raw', self.image_cb, 10)

        self.scan_client = ActionClient(self, ScanRequest, '/rad_check/scan')

        self.image_ready = False
        self.front_min = 10.0
        self.front_left_min = 10.0
        self.front_right_min = 10.0
        self.left_avg = 4.0
        self.right_avg = 4.0
        self.avoid_side = 0
        self.avoid_clearing = False

        self.lane_found = False
        self.lane_err = 0.0

        self.magenta_found = False
        self.magenta_err = 0.0
        self.magenta_area = 0.0
        self.magenta_d = 10.0

        self.yellow_found = False
        self.yellow_err = 0.0
        self.yellow_area = 0.0
        self.yellow_d = 10.0
        self.yellow_slope = 0.0

        self.green_found = False
        self.green_err = 0.0
        self.green_area = 0.0
        self.green_d = 10.0

        self.red_found = False
        self.red_err = 0.0
        self.red_area = 0.0
        self.red_d = 10.0

        self.state = 'PATROL_LANE'
        self.state_start = None
        self.leak_done = False
        self.goal_sent = False
        self.has_sample = True
        self.decon_count = 0

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('FRA2MO vision-based mission started (zero odometry)')

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, new_state):
        self.state = new_state
        self.state_start = self.sim_now()

    def elapsed(self):
        if self.state_start is None:
            self.state_start = self.sim_now()
            return 0.0
        return max(0.0, self.sim_now() - self.state_start)

    def cam_info_cb(self, msg):
        if msg.k[0] > 1.0 and msg.k[4] > 1.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])
            self.fy = float(msg.k[4])
            self.cy = float(msg.k[5])

    def pixel_row_to_dist(self, v):
        gamma = self.cam_pitch + math.atan2(v - self.cy, self.fy)
        if gamma <= 0.02:
            return 10.0
        return self.cam_height / math.tan(gamma)

    def lidar_cb(self, msg):
        ranges = np.array(msg.ranges, dtype=np.float32)
        n = len(ranges)
        angles = msg.angle_min + np.arange(n) * msg.angle_increment

        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        r = np.where(valid, ranges, msg.range_max)

        front_mask = np.abs(angles) < math.radians(40.0)
        fl_mask = (angles > math.radians(15.0)) & (angles < math.radians(105.0))
        fr_mask = (angles < -math.radians(15.0)) & (angles > -math.radians(105.0))
        left_mask = (angles > math.radians(45.0)) & (angles < math.radians(105.0))
        right_mask = (angles < -math.radians(45.0)) & (angles > -math.radians(105.0))

        r_clipped = np.minimum(r, 2.5)
        self.front_min = float(np.min(r[front_mask])) if np.any(front_mask) else 10.0
        self.front_left_min = float(np.min(r[fl_mask])) if np.any(fl_mask) else 10.0
        self.front_right_min = float(np.min(r[fr_mask])) if np.any(fr_mask) else 10.0
        self.left_avg = float(np.mean(r_clipped[left_mask])) if np.any(left_mask) else 4.0
        self.right_avg = float(np.mean(r_clipped[right_mask])) if np.any(right_mask) else 4.0

    def detect_floor_blob(self, mask, roi_y, min_area):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return False, 0.0, 0.0, 10.0, None
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < min_area:
            return False, 0.0, float(area), 10.0, None
        m = cv2.moments(largest)
        if m['m00'] <= 0:
            return False, 0.0, float(area), 10.0, None
        cx = m['m10'] / m['m00']
        err = (cx - self.cx) / (mask.shape[1] / 2.0)
        x, y, w, h = cv2.boundingRect(largest)
        v_top = float(y + roi_y)
        dist = self.pixel_row_to_dist(v_top)
        return True, float(err), float(area), float(dist), (x, y + roi_y, w, h)

    def compute_top_edge_slope(self, mask):
        left_band = mask[:, 50:110]
        right_band = mask[:, 210:270]
        l_rows = np.where(np.any(left_band > 0, axis=1))[0]
        r_rows = np.where(np.any(right_band > 0, axis=1))[0]
        if len(l_rows) == 0 or len(r_rows) == 0:
            return 0.0
        return float(l_rows[0] - r_rows[0])

    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        roi_y = 105
        floor_hsv = hsv[roi_y:, :]

        lane_mask = cv2.inRange(floor_hsv, np.array([84, 120, 100]), np.array([98, 255, 255]))
        self.lane_found, self.lane_err, _, _, l_box = self.detect_floor_blob(lane_mask, roi_y, 80)

        mag_mask = cv2.inRange(floor_hsv, np.array([140, 90, 70]), np.array([170, 255, 255]))
        self.magenta_found, self.magenta_err, self.magenta_area, self.magenta_d, m_box = (
            self.detect_floor_blob(mag_mask, roi_y, 120)
        )

        yel_mask = cv2.inRange(floor_hsv, np.array([24, 110, 110]), np.array([38, 255, 255]))
        self.yellow_found, self.yellow_err, self.yellow_area, self.yellow_d, y_box = (
            self.detect_floor_blob(yel_mask, roi_y, 140)
        )
        self.yellow_slope = self.compute_top_edge_slope(yel_mask) if self.yellow_found else 0.0

        grn_mask = cv2.inRange(floor_hsv, np.array([50, 80, 60]), np.array([80, 255, 255]))
        self.green_found, self.green_err, self.green_area, self.green_d, g_box = (
            self.detect_floor_blob(grn_mask, roi_y, 120)
        )

        red_m1 = cv2.inRange(floor_hsv, np.array([0, 120, 70]), np.array([8, 255, 255]))
        red_m2 = cv2.inRange(floor_hsv, np.array([172, 120, 70]), np.array([180, 255, 255]))
        red_mask = cv2.bitwise_or(red_m1, red_m2)
        self.red_found, self.red_err, self.red_area, self.red_d, r_box = (
            self.detect_floor_blob(red_mask, roi_y, 180)
        )

        cv2.line(frame, (0, roi_y), (frame.shape[1], roi_y), (180, 180, 180), 1)
        if l_box is not None:
            x, y, w, h = l_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 255, 0), 1)
        if m_box is not None:
            x, y, w, h = m_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 255), 2)
            cv2.putText(frame, f'LEAK {self.magenta_d:.2f}m', (x, max(15, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 0, 255), 1)
        if y_box is not None:
            x, y, w, h = y_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.putText(frame, f'PAD {self.yellow_d:.2f}m', (x, max(15, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
        if g_box is not None:
            x, y, w, h = g_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, f'CLEAN {self.green_d:.2f}m', (x, max(15, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 0), 1)
        if r_box is not None:
            x, y, w, h = r_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cv2.putText(frame, f'DECON {self.red_d:.2f}m', (x, max(15, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 1)

        cv2.putText(frame, f'STATE: {self.state}', (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 0), 2)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
        self.image_ready = True

    def send_scan_goal(self):
        if not self.scan_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('Waiting for /rad_check/scan action server...')
            return
        goal = ScanRequest.Goal()
        goal.has_sample = self.has_sample
        goal.tray_x = 0.0
        goal.tray_y = 0.0
        self.goal_sent = True
        self.get_logger().info(f'Sending ScanRequest (has_sample={self.has_sample})')
        future = self.scan_client.send_goal_async(goal, feedback_callback=self.feedback_cb)
        future.add_done_callback(self.goal_response_cb)

    def feedback_cb(self, fb_msg):
        fb = fb_msg.feedback
        self.get_logger().info(
            f'[KUKA] {fb.phase} {fb.progress:.0f}% (tau={fb.max_joint_torque:.1f} Nm, dose={fb.radiation_rate:.3f} uSv/h)'
        )

    def goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Scan goal rejected, retrying...')
            self.goal_sent = False
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_cb)

    def result_cb(self, future):
        res = future.result().result
        self.get_logger().info(
            f'Scan result: cleared={res.cleared}, peak_dose={res.peak_dose:.3f} ({res.message})'
        )
        self.has_sample = False
        if res.cleared:
            self.set_state('ENTER_CLEAN_ZONE')
        else:
            self.set_state('BACK_TO_DECON')

    def control_loop(self):
        if not self.image_ready:
            return

        cmd = Twist()

        if self.state == 'PATROL_LANE':
            if not self.leak_done and self.magenta_found and self.magenta_d <= 0.95:
                self.set_state('APPROACH_LEAK')
                self.get_logger().info(f'Magenta leak detected at {self.magenta_d:.2f} m: approaching visually')
            elif self.front_min < 0.62:
                self.avoid_side = -1 if self.right_avg >= 0.80 else 1
                self.avoid_clearing = False
                self.set_state('OBSTACLE_AVOID')
                self.get_logger().info('Obstacle ahead: reactive LiDAR avoidance')
            elif self.yellow_found and self.yellow_area >= 400.0 and self.yellow_d <= 1.05:
                self.set_state('DOCK_SCAN_PAD')
                self.get_logger().info(f'Yellow scan pad locked at {self.yellow_d:.2f} m: visual docking')
            else:
                cmd.linear.x = 0.22
                if self.lane_found:
                    cmd.angular.z = clamp(-0.90 * self.lane_err, -0.55, 0.55)

        elif self.state == 'APPROACH_LEAK':
            if not self.magenta_found:
                cmd.angular.z = -0.45
            elif self.magenta_d <= 0.45:
                self.leak_done = True
                self.set_state('INSPECT_HOLD')
                self.get_logger().info(f'Leak reached ({self.magenta_d:.2f} m): sampling air...')
            else:
                cmd.angular.z = clamp(-0.90 * self.magenta_err, -0.55, 0.55)
                if abs(self.magenta_err) < 0.35:
                    cmd.linear.x = 0.14

        elif self.state == 'INSPECT_HOLD':
            if self.elapsed() >= 2.5:
                self.set_state('REACQUIRE_LANE')
                self.get_logger().info('Sample acquired: visually reacquiring corridor lane')

        elif self.state == 'REACQUIRE_LANE':
            if self.lane_found and abs(self.lane_err) < 0.25:
                self.set_state('PATROL_LANE')
            else:
                cmd.angular.z = 0.50

        elif self.state == 'OBSTACLE_AVOID':
            side_min = self.front_right_min if self.avoid_side > 0 else self.front_left_min
            if self.front_min < 0.62:
                cmd.linear.x = 0.10 if self.front_min > 0.38 else 0.04
                cmd.angular.z = self.avoid_side * 0.58
                self.avoid_clearing = False
            elif not self.avoid_clearing:
                if side_min < 0.50:
                    cmd.linear.x = 0.20
                    side_push = max(0.0, 0.34 - side_min) * 2.2 * self.avoid_side
                    cmd.angular.z = clamp(side_push, -0.45, 0.45)
                else:
                    self.avoid_clearing = True
            else:
                if self.lane_found and abs(self.lane_err) < 0.25:
                    self.avoid_side = 0
                    self.avoid_clearing = False
                    self.set_state('PATROL_LANE')
                else:
                    cmd.linear.x = 0.14
                    cmd.angular.z = -self.avoid_side * 0.38

        elif self.state == 'DOCK_SCAN_PAD':
            if self.yellow_found and self.yellow_d <= 0.26:
                self.set_state('SQUARE_PAD')
            else:
                cmd.linear.x = 0.16 if self.yellow_d > 0.55 else 0.09
                if self.yellow_found:
                    if self.yellow_d > 0.45:
                        cmd.angular.z = clamp(-0.85 * self.yellow_err, -0.50, 0.50)
                    else:
                        cmd.angular.z = clamp(0.04 * self.yellow_slope, -0.35, 0.35)

        elif self.state == 'SQUARE_PAD':
            if abs(self.yellow_slope) > 2.5 and self.elapsed() < 1.5:
                cmd.angular.z = clamp(0.05 * self.yellow_slope, -0.30, 0.30)
            else:
                self.goal_sent = False
                self.set_state('WAIT_SCAN')
                self.get_logger().info(f'Docked visually on scan_pad (d_far={self.yellow_d:.2f} m)')

        elif self.state == 'WAIT_SCAN':
            if not self.goal_sent:
                self.send_scan_goal()

        elif self.state == 'ENTER_CLEAN_ZONE':
            if self.green_found and self.green_d <= 0.33:
                self.set_state('DONE')
                self.get_logger().info('MISSION COMPLETE: FRA2MO visually docked in clean_zone!')
            else:
                cmd.linear.x = 0.24 if self.green_d > 0.80 else 0.12
                if self.green_found:
                    cmd.angular.z = clamp(-0.85 * self.green_err, -0.55, 0.55)
                elif self.lane_found:
                    cmd.angular.z = clamp(-0.80 * self.lane_err, -0.45, 0.45)

        elif self.state == 'BACK_TO_DECON':
            if self.elapsed() < 5.0:
                cmd.linear.x = -0.20
            else:
                self.set_state('SEEK_DECON')
                self.get_logger().info('Searching visually for red decon_bay...')

        elif self.state == 'SEEK_DECON':
            if self.red_found and abs(self.red_err) < 0.15:
                self.set_state('ENTER_DECON')
                self.get_logger().info(f'Red decon_bay locked at {self.red_d:.2f} m: entering visually')
            else:
                cmd.angular.z = 0.50

        elif self.state == 'ENTER_DECON':
            if self.red_found and self.red_d <= 0.28:
                self.set_state('DECON_HOLD')
                self.get_logger().info('Inside decon_bay: running 4.0 s HEPA decontamination...')
            else:
                cmd.linear.x = 0.14
                if self.red_found:
                    cmd.angular.z = clamp(-0.85 * self.red_err, -0.45, 0.45)

        elif self.state == 'DECON_HOLD':
            if self.elapsed() >= 4.0:
                self.decon_count += 1
                if self.decon_count > self.max_retries:
                    self.set_state('DONE')
                    self.get_logger().warn('Max re-scan retries reached: remaining in quarantine.')
                else:
                    self.set_state('EXIT_DECON')
                    self.get_logger().info('Decontamination complete: backing out to corridor')

        elif self.state == 'EXIT_DECON':
            if self.elapsed() < 4.25:
                cmd.linear.x = -0.20
            else:
                self.set_state('SEEK_SCAN_PAD')
                self.get_logger().info('Searching visually for yellow scan_pad for re-scan...')

        elif self.state == 'SEEK_SCAN_PAD':
            if self.yellow_found and abs(self.yellow_err) < 0.18:
                self.set_state('DOCK_SCAN_PAD')
                self.get_logger().info(f'Yellow scan_pad re-acquired at {self.yellow_d:.2f} m')
            else:
                cmd.angular.z = -0.50

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = Fra2moMissionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
