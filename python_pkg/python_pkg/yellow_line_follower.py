#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
import threading

class YellowLineFollower(Node):
    def __init__(self):
        super().__init__('yellow_line_follower')
        self.active = False
        self.steering_value = 0.0
        self.lateral_value = 0.0 
        self.last_steering_values = [0.0] * 5  # 用于平滑转向值
        
        # 创建互斥锁保护数据访问
        self.steering_lock = threading.Lock()
        self.lateral_lock = threading.Lock()
        
        # 订阅相机图像话题
        camera_topic = self.declare_parameter('camera_topic', '/rgb_camera/image_raw').value
        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            qos_profile=qos_profile_sensor_data)
        
        self.bridge = CvBridge()
        self.get_logger().info('黄线循迹节点已初始化，监听话题: %s' % camera_topic)

        # 新建发布器，用于发布可视化图像（话题名称可根据需要修改）
        self.image_pub = self.create_publisher(Image, 'visualization_image', 10)

        # 参数化黄色HSV范围
        self.yellow_lower = np.array([20, 100, 100])  # HSV下限
        self.yellow_upper = np.array([40, 255, 255])  # HSV上限
        
        # 参数化图像显示开关（在此处表示是否发布可视化图像）
        self.show_image = self.declare_parameter('show_image', True).value
        
        # ROI参数（感兴趣区域）
        self.roi_height_ratio = 0.3  # ROI高度占图像高度的比例
        self.roi_width_ratio = 0.8   # ROI宽度占图像宽度的比例
        self.roi_vertical_offset = 0.1  # ROI垂直偏移（从底部向上的比例）
        
        # 右线跟踪参数
        self.right_line_target = 0.5  # 目标位置（图像宽度的比例）
        self.steering_gain = 1.0      # 转向增益
        self.adaptive_roi = False      # 是否启用自适应ROI

    def update_roi_params(self, height_ratio=None, width_ratio=None, vertical_offset=None):
        """更新ROI参数"""
        if height_ratio is not None:
            self.roi_height_ratio = height_ratio
        if width_ratio is not None:
            self.roi_width_ratio = width_ratio
        if vertical_offset is not None:
            self.roi_vertical_offset = vertical_offset
        self.get_logger().info(f'更新ROI参数: 高度比={self.roi_height_ratio}, 宽度比={self.roi_width_ratio}, 垂直偏移={self.roi_vertical_offset}')

    def update_right_line_params(self, target_position=None, steering_gain=None, adaptive_roi=None):
        """更新右线跟踪参数"""
        if target_position is not None:
            self.right_line_target = target_position
        if steering_gain is not None:
            self.steering_gain = steering_gain
        if adaptive_roi is not None:
            self.adaptive_roi = adaptive_roi
        self.get_logger().info(f'更新右线参数: 目标位置={self.right_line_target}, 转向增益={self.steering_gain}, 自适应ROI={self.adaptive_roi}')

    def image_callback(self, msg):
        if not self.active:
            return
            
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f'CV Bridge错误: {e}')
            return

        # 获取图像尺寸
        height, width = cv_image.shape[:2]
        
        # 计算ROI
        roi_height = int(height * self.roi_height_ratio)
        roi_width = int(width * self.roi_width_ratio)
        roi_x = int(width - roi_width)
        roi_y = int(height - roi_height)
        
        # 提取ROI
        roi = cv_image[roi_y:roi_y+roi_height, roi_x:roi_x+roi_width]
        
        # 转换到HSV色彩空间
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        
        # 创建黄色掩码
        yellow_mask = cv2.inRange(hsv, self.yellow_lower, self.yellow_upper)
        
        # 应用形态学操作改善掩码质量
        kernel = np.ones((5, 5), np.uint8)
        yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_OPEN, kernel)
        yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_CLOSE, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(yellow_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # 初始化选择结果
        best_contour = None
        min_distance = float('inf')
        best_cx = None
        best_cy = None

        # 定义 ROI 底部中心点坐标
        bottom_center = (roi_width / 2, roi_height)

        if contours:
            # 遍历所有轮廓，计算其中心点与 ROI 底部中心的距离
            for contour in contours:
                M = cv2.moments(contour)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    # 计算欧几里得距离
                    distance = ((cx - bottom_center[0]) ** 2 + (cy - bottom_center[1]) ** 2) ** 0.5
                    if distance < min_distance:
                        min_distance = distance
                        best_contour = contour
                        best_cx = cx
                        best_cy = cy

        # 如果找到了合适的轮廓，使用它计算黄线位置、斜率以及控制信号
        if best_contour is not None:
            # 将横坐标归一化到 ROI 宽度范围（用于视觉反馈，可选）
            right_line_pos = best_cx / roi_width

            # 计算水平距离误差（相对于ROI底部中心）
            # 注意：这里计算误差时将误差归一化到[-1, 1]区间（假设 best_cx 在 [0, roi_width] 内）
            distance_error = (best_cx - (roi_width / 2)) / (roi_width / 2)

            # 尝试拟合直线，获取斜率
            if len(best_contour) >= 2:
                [vx, vy, x0, y0] = cv2.fitLine(best_contour, cv2.DIST_L2, 0, 0.01, 0.01)
                slope = float(vy / vx)
                angle = float(np.arctan(slope))
            else:
                angle = 0.0

            # 定义控制增益参数（可通过参数服务器或动态调参调整）
            turning_gain = 0.8   # 控制转向的增益（根据实际情况调试）
            lateral_gain = 0.5   # 控制左右平移的增益

            # 计算控制信号
            turning_control = angle * turning_gain       # 转向控制信号（单位可为角速度或转向角）
            lateral_control = distance_error * lateral_gain  # 左右平移控制信号（正值右移，负值左移）

            # 更新控制信号
            with self.steering_lock:
                self.steering_value = turning_control
            with self.lateral_lock:
                self.lateral_value = lateral_control

            self.get_logger().info(f'黄线中心归一化: {right_line_pos:.2f}, 距离误差: {distance_error:.2f}, '
                                   f'斜率角度: {angle:.2f} rad, 转向控制: {turning_control:.2f}, '
                                   f'平移控制: {lateral_control:.2f}')
            
            # 在ROI上绘制检测结果
            cv2.circle(roi, (best_cx, best_cy), 5, (0, 0, 255), -1)
            cv2.drawContours(roi, [best_contour], 0, (0, 255, 0), 2)
            if len(best_contour) >= 2:
                lefty = int((-x0 * vy / vx) + y0)
                righty = int(((roi_width - x0) * vy / vx) + y0)
                cv2.line(roi, (roi_width - 1, righty), (0, lefty), (255, 0, 0), 2)
        else:
            self.get_logger().warning('未检测到右侧黄线')
        
        # 在原始图像上绘制ROI区域
        cv2.rectangle(cv_image, (roi_x, roi_y), (roi_x + roi_width, roi_y + roi_height), (0, 255, 255), 2)
        
        # 将ROI图像覆盖回原图（可选，用于显示检测结果）
        cv_image[roi_y:roi_y+roi_height, roi_x:roi_x+roi_width] = roi

        # 发布处理后的图像消息（如果开启了可视化发布）
        if self.show_image:
            try:
                vis_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
                self.image_pub.publish(vis_msg)
            except CvBridgeError as e:
                self.get_logger().error(f'CV Bridge发布图像错误: {e}')

    def get_steering_value(self):
        """获取当前的转向值"""
        with self.steering_lock:
            return self.steering_value

    def get_lateral_value(self):
        """获取当前的左右平移值"""
        with self.steering_lock:
            return self.lateral_value

    def start_following(self):
        """启动黄线循迹"""
        self.active = True
        self.get_logger().info("黄线循迹已启动")

    def stop_following(self):
        """停止黄线循迹"""
        self.active = False
        with self.steering_lock:
            self.steering_value = 0.0
            self.last_steering_values = [0.0] * len(self.last_steering_values)
        self.get_logger().info("黄线循迹已停止")

def main(args=None):
    rclpy.init(args=args)
    line_follower = YellowLineFollower()
    
    try:
        line_follower.start_following()
        rclpy.spin(line_follower)
    except KeyboardInterrupt:
        line_follower.get_logger().info('接收到键盘中断，关闭黄线循迹。')
    except Exception as e:
        line_follower.get_logger().error(f'意外错误: {e}')
    finally:
        # 清理资源
        line_follower.stop_following()
        line_follower.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
