#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
import threading

class EightNeighborLineFollower(Node):
    def __init__(self):
        super().__init__('eight_neighbor_line_follower')
        self.active = False
        self.steering_value = 0.0
        self.lateral_value = 0.0
        self.last_steering_values = [0.0] * 5  # smoothing buffer
        self.steering_lock = threading.Lock()
        self.lateral_lock = threading.Lock()

        camera_topic = self.declare_parameter('camera_topic', '/rgb_camera/image_raw').value
        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            qos_profile=qos_profile_sensor_data)

        self.bridge = CvBridge()
        self.get_logger().info(f'八邻域灰度循迹节点已初始化，监听: {camera_topic}')

        self.image_pub = self.create_publisher(Image, 'viz_image', 10)
        self.show_image = self.declare_parameter('show_image', True).value

        # ROI parameters
        self.roi_height_ratio = self.declare_parameter('roi_height_ratio', 0.3).value
        self.roi_width_ratio = self.declare_parameter('roi_width_ratio', 0.8).value
        self.roi_offset_ratio = self.declare_parameter('roi_offset_ratio', 0.1).value

        # control gains
        self.turning_gain = self.declare_parameter('turning_gain', 1.2).value
        self.lateral_gain = self.declare_parameter('lateral_gain', 0.5).value

    def image_callback(self, msg: Image):
        if not self.active:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge错误: {e}')
            return

        h, w = frame.shape[:2]
        rh = int(h * self.roi_height_ratio)
        ry = int(h - rh - h * self.roi_offset_ratio)
        rw = int(w * self.roi_width_ratio)
        rx = int((w - rw) / 2)
        roi = frame[ry:ry+rh, rx:rx+rw]

        # process ROI with 8-neighbor grayscale tracing
        track_pts = self.trace_line_8nbr(roi)

        if track_pts:
            # fit a line y = m*x + b
            xs = np.array([pt[0] for pt in track_pts])
            ys = np.array([pt[1] for pt in track_pts])
            m, b = np.polyfit(xs, ys, 1)
            # compute angle: arctan(dy/dx)
            angle = np.arctan(m)
            # calculate lateral offset: last point x relative to center
            last_x = track_pts[0][0]
            center_x = rw / 2
            lateral_error = (last_x - center_x) / center_x

            steering = angle * self.turning_gain
            lateral = lateral_error * self.lateral_gain
        else:
            steering = 0.0
            lateral = 0.0
            self.get_logger().warning('未找到轨迹点，控制置零')

        # update controls
        with self.steering_lock:
            self.steering_value = steering
        with self.lateral_lock:
            self.lateral_value = lateral

        # visualization
        vis = frame.copy()
        # draw ROI rectangle
        cv2.rectangle(vis, (rx, ry), (rx+rw, ry+rh), (0,255,0), 2)
        # draw tracked points
        for x, y in track_pts:
            cv2.circle(vis, (rx + int(x), ry + int(y)), 3, (0,0,255), -1)
        if self.show_image:
            try:
                img_msg = self.bridge.cv2_to_imgmsg(vis, 'bgr8')
                self.image_pub.publish(img_msg)
            except CvBridgeError as e:
                self.get_logger().error(f'可视化发布错误: {e}')

    def trace_line_8nbr(self, roi: np.ndarray):
        '''使用八邻域在二值化灰度图中追踪线，从底部中心开始向上搜索'''  
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        h, w = binary.shape
        # start from bottom center
        x, y = w // 2, h - 1
        pts = []
        # search up to a fraction of height
        max_steps = int(h * 0.8)
        for _ in range(max_steps):
            # find neighbors 8-connected that are white
            found = False
            for dx in [-1, 0, 1]:
                for dy in [-1, 0, 1]:
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < w and 0 <= ny < h and binary[ny, nx] == 255:
                        pts.append((nx, ny))
                        x, y = nx, ny - 1  # move up
                        found = True
                        break
                if found:
                    break
            if not found:
                break
        # return list of tracked points
        return pts[::-1]  # from top to bottom

    def start_following(self):
        self.active = True
        self.get_logger().info('循迹已启动')

    def stop_following(self):
        self.active = False
        with self.steering_lock:
            self.steering_value = 0.0
        with self.lateral_lock:
            self.lateral_value = 0.0
        self.get_logger().info('循迹已停止')

    def get_steering_value(self):
        with self.steering_lock:
            return self.steering_value

    def get_lateral_value(self):
        with self.lateral_lock:
            return self.lateral_value


def main(args=None):
    rclpy.init(args=args)
    follower = EightNeighborLineFollower()
    follower.start_following()
    try:
        rclpy.spin(follower)
    except KeyboardInterrupt:
        follower.get_logger().info('键盘中断')
    finally:
        follower.stop_following()
        follower.destroy_node()
        rclpy.shutdown()
