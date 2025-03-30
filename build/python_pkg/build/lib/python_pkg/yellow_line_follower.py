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
        self.last_steering_values = [0.0] * 5  # 用于平滑转向值
        
        # 创建互斥锁保护数据访问
        self.steering_lock = threading.Lock()
        
        # 订阅相机图像话题
        camera_topic = self.declare_parameter('camera_topic', '/rgb_camera/image_raw').value
        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            qos_profile=qos_profile_sensor_data)
        
        self.bridge = CvBridge()
        self.get_logger().info('黄线循迹节点已初始化，监听话题: %s' % camera_topic)

        # 参数化黄色HSV范围
        self.yellow_lower = np.array([20, 100, 100])  # HSV下限
        self.yellow_upper = np.array([40, 255, 255])  # HSV上限
        
        # 参数化图像显示开关
        self.show_image = self.declare_parameter('show_image', True).value
        
        # ROI参数（感兴趣区域）
        self.roi_height_ratio = 0.3  # ROI高度占图像高度的比例
        self.roi_width_ratio = 0.8   # ROI宽度占图像宽度的比例
        self.roi_vertical_offset = 0.1  # ROI垂直偏移（从底部向上的比例）
        
        # 右线跟踪参数
        self.right_line_target = 0.5  # 目标位置（图像宽度的比例）
        self.steering_gain = 2.0      # 转向增益
        self.adaptive_roi = True      # 是否启用自适应ROI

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
        roi_x = int((width - roi_width) / 2)
        roi_y = int(height - roi_height - height * self.roi_vertical_offset)
        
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
        
        # 初始化黄线位置
        right_line_pos = None
        
        if contours:
            # 按面积排序轮廓
            contours = sorted(contours, key=cv2.contourArea, reverse=True)
            
            # 查找右侧黄线
            for contour in contours:
                # 计算轮廓的中心点
                M = cv2.moments(contour)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    
                    # 检查是否为有效的右侧线
                    if cx > roi_width / 2:  # 在右半部分
                        right_line_pos = cx / roi_width
                        
                        # 调试信息和可视化
                        if self.show_image:
                            cv2.circle(roi, (cx, cy), 5, (0, 0, 255), -1)
                            cv2.drawContours(roi, [contour], 0, (0, 255, 0), 2)
                           # 尝试拟合一条直线并绘制
                        if len(contour) >= 2:
                            # 拟合直线, 返回向量 (vx, vy) 和直线上一点 (x0, y0)
                            [vx, vy, x0, y0] = cv2.fitLine(contour, cv2.DIST_L2, 0, 0.01, 0.01)
                            # 计算直线的两个端点
                            lefty = int((-x0 * vy / vx) + y0)
                            righty = int(((roi_width - x0) * vy / vx) + y0)
                            cv2.line(roi, (roi_width - 1, righty), (0, lefty), (255, 0, 0), 2)
                        break
            
            # 如果找到右线，计算转向值
            if right_line_pos is not None:
                # 计算偏差（目标位置 - 当前位置）
                error = self.right_line_target - right_line_pos
                
                # 计算转向值（负值为左转，正值为右转）
                with self.steering_lock:
                    new_steering = error * self.steering_gain
                    
                    # 平滑转向值
                    self.last_steering_values.pop(0)
                    self.last_steering_values.append(new_steering)
                    self.steering_value = sum(self.last_steering_values) / len(self.last_steering_values)
                
                self.get_logger().debug(f'右线位置: {right_line_pos:.2f}, 转向值: {self.steering_value:.2f}')
                
                # 如果启用自适应ROI，根据黄线位置调整ROI
                if self.adaptive_roi and right_line_pos > 0.8:
                    self.roi_width_ratio = min(self.roi_width_ratio + 0.02, 0.9)
                elif self.adaptive_roi and right_line_pos < 0.4:
                    self.roi_width_ratio = max(self.roi_width_ratio - 0.02, 0.6)
            else:
                self.get_logger().warning('未检测到右侧黄线')
        else:
            self.get_logger().warning('未检测到黄线')
            
        # 显示调试图像
        if self.show_image:
            # 在原始图像上绘制ROI区域
            cv2.rectangle(cv_image, (roi_x, roi_y), (roi_x + roi_width, roi_y + roi_height), (0, 255, 255), 2)
            
            # 显示原始图像和处理后的ROI
            cv2.imshow("原始图像", cv_image)
            #cv2.imshow("黄线掩码", yellow_mask)
            cv2.imshow("ROI", roi)
            cv2.waitKey(1)

    def get_steering_value(self):
        """获取当前的转向值"""
        with self.steering_lock:
            return self.steering_value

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
        
        # 关闭所有OpenCV窗口
        if self.show_image:
            cv2.destroyAllWindows()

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
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main() 