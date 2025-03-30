#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
import time
import os

class YellowLineFollower(Node):
    def __init__(self):
        super().__init__('yellow_line_follower')
        
        # 参数声明
        self.camera_topic = self.declare_parameter('camera_topic', '/rgb_camera/image_raw').value
        self.show_image = self.declare_parameter('show_image', True).value
        self.active = self.declare_parameter('active', False).value
        
        # 添加可视化频率参数
        self.visualization_rate = self.declare_parameter('visualization_rate', 20).value  # 降低到每秒3帧
        self.last_visualization_time = time.time()
        
        # 添加是否显示掩码图像的参数
        self.show_mask = self.declare_parameter('show_mask', False).value  # 默认不显示掩码
        
        # 添加ROI配置参数 - 调整默认值以更好地捕捉右侧线条
        self.roi_height_ratio = self.declare_parameter('roi_height_ratio', 0.4).value  # 增加高度比例
        self.roi_width_ratio = self.declare_parameter('roi_width_ratio', 0.5).value  # 宽度设为一半
        self.roi_vertical_offset = self.declare_parameter('roi_vertical_offset', 0.1).value  # 向上偏移一点
        
        # 添加右侧线条跟踪参数
        self.right_line_target_position = self.declare_parameter('right_line_target_position', 0.5).value  # 目标位置(0.5表示ROI中间)
        self.right_line_steering_gain = self.declare_parameter('right_line_steering_gain', 2.0).value  # 转向增益
        self.adaptive_roi = self.declare_parameter('adaptive_roi', True).value  # 是否启用自适应ROI
        
        # 黄色的HSV范围 (RGB 255,255,0对应的HSV范围)
        self.yellow_lower = np.array([20, 100, 100])
        self.yellow_upper = np.array([40, 255, 255])
        
        # 添加线条形状分析参数
        self.right_line_points = []  # 存储右线上的多个点
        self.right_line_slope = 0.0  # 右线斜率
        self.right_line_curvature = 0.0  # 右线曲率
        
        # 新的控制参数权重
        self.position_weight = self.declare_parameter('position_weight', 0.6).value
        self.slope_weight = self.declare_parameter('slope_weight', 0.3).value
        self.curvature_weight = self.declare_parameter('curvature_weight', 0.1).value
        self.slope_gain = self.declare_parameter('slope_gain', 1.5).value
        self.curvature_gain = self.declare_parameter('curvature_gain', 0.5).value
        
        # 创建图像订阅
        self.subscription = self.create_subscription(
            Image,
            self.camera_topic,
            self.image_callback,
            qos_profile=qos_profile_sensor_data)
        
        # 创建调试图像发布者
        self.debug_image_publisher = self.create_publisher(
            Image,
            'yellow_line_debug',
            10)
            
        # 创建掩码图像发布者
        self.mask_image_publisher = self.create_publisher(
            Image,
            'yellow_mask_debug',
            10)
        
        # 初始化CV桥接器
        self.bridge = CvBridge()
        
        # 状态变量
        self.left_line = None
        self.right_line = None
        self.center_line = []
        self.last_steering_value = 0.0
        self.last_right_line_x = None  # 用于跟踪右线的位置
        
        self.get_logger().info(f'Yellow line follower initialized on camera topic: {self.camera_topic}')
    
    def image_callback(self, msg):
        if not self.active:
            return
        
        # 检查是否需要处理这一帧用于可视化
        current_time = time.time()
        need_visualization = self.show_image and (current_time - self.last_visualization_time) >= (1.0 / self.visualization_rate)
        
        # 如果不需要可视化且上一帧已经计算了转向值，可以跳过处理
        if not need_visualization and self.last_steering_value != 0.0:
            # 每隔几帧才处理一次，减少CPU负载
            if not hasattr(self, 'skip_counter'):
                self.skip_counter = 0
            
            self.skip_counter += 1
            if self.skip_counter < 3:  # 每3帧处理一次
                return
            
            self.skip_counter = 0
        
        try:
            # 将ROS图像消息转换为OpenCV格式
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge error: {e}')
            return
        
        # 处理图像以检测黄线
        processed_frame, yellow_mask, left_line, right_line, center_line, contours = self.process_frame(frame, need_visualization)
        
        # 计算转向值
        steering = self.calculate_steering(center_line, frame.shape[1])
        
        # 可视化结果（如果启用）
        if need_visualization:
            self.publish_debug_images(processed_frame, yellow_mask, left_line, right_line, center_line, contours)
            self.last_visualization_time = current_time
    
    def process_frame(self, frame, need_visualization=False):
        # 获取图像尺寸
        height, width = frame.shape[:2]
        
        # 使用参数计算ROI
        roi_height = int(height * self.roi_height_ratio)
        roi_y = height - roi_height - int(height * self.roi_vertical_offset)
        
        # 确保roi_y在有效范围内
        roi_y = max(0, min(roi_y, height - 1))
        
        # 计算ROI宽度
        roi_width = int(width * self.roi_width_ratio)
        
        # 自适应ROI位置
        if self.adaptive_roi and self.last_right_line_x is not None:
            roi_x = int(self.last_right_line_x - roi_width * 0.5)
            roi_x = max(0, min(width - roi_width, roi_x))
        else:
            # 从右侧开始
            roi_x = width - roi_width
        
        # 确保ROI在图像范围内
        roi_height = min(roi_height, height - roi_y)
        roi_width = min(roi_width, width - roi_x)
        
        # 创建感兴趣区域(ROI)
        roi = frame[roi_y:roi_y+roi_height, roi_x:roi_x+roi_width]
        
        # 转换到HSV色彩空间
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        
        # 创建黄色的掩码
        yellow_mask = cv2.inRange(hsv, self.yellow_lower, self.yellow_upper)
        
        # 应用形态学操作
        kernel = np.ones((5, 5), np.uint8)
        yellow_mask = cv2.erode(yellow_mask, kernel, iterations=1)
        yellow_mask = cv2.dilate(yellow_mask, kernel, iterations=2)
        
        # 找到掩码中的轮廓
        contours, _ = cv2.findContours(yellow_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # 过滤掉太小的轮廓
        min_contour_area = 100
        contours = [c for c in contours if cv2.contourArea(c) > min_contour_area]
        
        # 按面积排序轮廓
        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        
        # 初始化变量
        left_line = None
        right_line = None
        right_line_points = []  # 存储右线上的多个点
        right_line_slope = 0.0  # 右线斜率
        right_line_curvature = 0.0  # 右线曲率
        center_line = []
        
        # 处理找到的轮廓 - 计算右线的形状特性
        if len(contours) > 0:
            # 找到最大的轮廓
            largest_contour = contours[0]
            
            # 1. 提取轮廓上的点
            # 我们需要提取多个点来计算斜率和曲率
            # 使用多边形逼近简化轮廓
            epsilon = 0.02 * cv2.arcLength(largest_contour, True)
            approx_curve = cv2.approxPolyDP(largest_contour, epsilon, True)
            
            # 2. 收集轮廓上的点
            if len(approx_curve) >= 2:  # 至少需要两个点来计算斜率
                # 将点从ROI坐标转换到全局坐标
                right_line_points = [(p[0][0] + roi_x, p[0][1] + roi_y) for p in approx_curve]
                
                # 按y坐标排序点 (从下到上)
                right_line_points.sort(key=lambda p: p[1], reverse=True)
                
                # 3. 计算斜率 - 使用线段两端点
                if len(right_line_points) >= 2:
                    bottom_point = right_line_points[0]  # 最底部的点
                    top_point = right_line_points[-1]  # 最顶部的点
                    
                    # 防止除以零
                    dx = top_point[0] - bottom_point[0]
                    dy = top_point[1] - bottom_point[1]
                    
                    if abs(dy) > 1e-5:  # 避免除以零
                        right_line_slope = dx / dy  # 注意：dy是负的，因为y轴向下
                    else:
                        right_line_slope = 0
                    
                    # 4. 计算曲率 (简化版) - 如果有足够多的点
                    if len(right_line_points) >= 3:
                        # 使用中间点和两端点计算简单曲率
                        middle_idx = len(right_line_points) // 2
                        middle_point = right_line_points[middle_idx]
                        
                        # 计算中间点到起点和终点连线的距离
                        # 这给出了一个简单的曲率度量
                        a = bottom_point
                        b = top_point
                        c = middle_point
                        
                        # 计算点c到线段ab的距离
                        if abs(b[0] - a[0]) > 1e-5 or abs(b[1] - a[1]) > 1e-5:  # 确保ab不是一个点
                            line_length = ((b[0] - a[0])**2 + (b[1] - a[1])**2)**0.5
                            if line_length > 0:
                                area = abs((b[0] - a[0])*(c[1] - a[1]) - (b[1] - a[1])*(c[0] - a[0]))
                                right_line_curvature = area / line_length
                
                    # 5. 使用右线的几何中心作为右线位置
                    if right_line_points:
                        center_x = sum(p[0] for p in right_line_points) / len(right_line_points)
                        center_y = sum(p[1] for p in right_line_points) / len(right_line_points)
                        right_line = (int(center_x), int(center_y))
                        
                        # 更新右线位置用于下一帧的自适应ROI
                        self.last_right_line_x = center_x
            
            # 如果轮廓点太少，退回到基本方法
            if not right_line and largest_contour.shape[0] > 0:
                M = cv2.moments(largest_contour)
                if M["m00"] > 0:
                    center_x = int(M["m10"] / M["m00"]) + roi_x
                    center_y = int(M["m01"] / M["m00"]) + roi_y
                    right_line = (center_x, center_y)
                    self.last_right_line_x = center_x
        
        # 保存线条特性
        self.right_line = right_line
        self.right_line_points = right_line_points
        self.right_line_slope = right_line_slope
        self.right_line_curvature = right_line_curvature
        
        # 创建调试帧
        debug_frame = frame
        if need_visualization:
            debug_frame = frame.copy()
            # 绘制ROI边界
            cv2.rectangle(debug_frame, (roi_x, roi_y), (roi_x+roi_width, roi_y+roi_height), (0, 255, 0), 2)
            
            # 在调试图像上绘制检测到的轮廓
            debug_roi = debug_frame[roi_y:roi_y+roi_height, roi_x:roi_x+roi_width]
            cv2.drawContours(debug_roi, contours, -1, (0, 255, 255), 2)
            debug_frame[roi_y:roi_y+roi_height, roi_x:roi_x+roi_width] = debug_roi
            
            # 绘制右线上的点
            for point in right_line_points:
                cv2.circle(debug_frame, point, 3, (255, 0, 0), -1)
            
            # 绘制斜率信息
            if right_line:
                slope_text = f"Slope: {right_line_slope:.2f}"
                curv_text = f"Curv: {right_line_curvature:.2f}"
                cv2.putText(debug_frame, slope_text, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                cv2.putText(debug_frame, curv_text, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        
        # 创建全尺寸的掩码
        full_mask = np.zeros((height, width), dtype=np.uint8)
        if need_visualization:
            full_mask[roi_y:roi_y+roi_height, roi_x:roi_x+roi_width] = yellow_mask
        
        return debug_frame, full_mask, left_line, right_line, center_line, contours
    
    def publish_debug_images(self, frame, yellow_mask, left_line, right_line, center_line, contours):
        try:
            # 1. 降低图像分辨率更多以提高性能
            scale_factor = 0.3  # 缩小为原来的30%，比之前的0.5更小
            
            # 2. 直接在原始帧上绘制，避免多次复制
            display_frame = cv2.resize(frame, (0, 0), fx=scale_factor, fy=scale_factor)
            display_mask = cv2.resize(yellow_mask, (0, 0), fx=scale_factor, fy=scale_factor)
            
            # 获取缩放后的图像尺寸
            height, width = display_frame.shape[:2]
            
            # 3. 简化绘制的元素
            # 绘制左右线的中心点 - 使用更小的圆点
            if right_line:
                scaled_right = (int(right_line[0] * scale_factor), int(right_line[1] * scale_factor))
                cv2.circle(display_frame, scaled_right, 5, (0, 0, 255), -1)  # 减小圆点大小
                # 简化标签
                cv2.putText(display_frame, "R", (scaled_right[0]+5, scaled_right[1]-5), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)  # 减小字体和线宽
            
            # 绘制中心线 - 简化为单一线条
            if len(center_line) > 1:
                # 只绘制起点和终点的连线，而不是所有点
                start_point = (int(center_line[0][0] * scale_factor), int(center_line[0][1] * scale_factor))
                end_point = (int(center_line[-1][0] * scale_factor), int(center_line[-1][1] * scale_factor))
                cv2.line(display_frame, start_point, end_point, (0, 255, 255), 2)  # 减小线宽
            
            # 简化状态文本
            if self.has_both_lines():
                status_text = "Both"
                status_color = (0, 255, 0)  # 绿色
            elif self.right_line:
                status_text = "Right"
                status_color = (255, 165, 0)  # 橙色
            else:
                status_text = "None"
                status_color = (0, 0, 255)  # 红色
            
            # 添加简化的转向值文本
            steering_text = f"S:{self.last_steering_value:.1f}"
            cv2.putText(display_frame, steering_text, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
            cv2.putText(display_frame, status_text, (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.4, status_color, 1)
            
            # 4. 使用JPEG压缩来减少网络带宽
            # 将图像转换为JPEG格式
            encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 70]  # 70%质量的JPEG
            _, jpeg_image = cv2.imencode('.jpg', display_frame, encode_param)
            compressed_image = cv2.imdecode(jpeg_image, cv2.IMREAD_COLOR)
            
            # 5. 发布压缩后的图像
            debug_msg = self.bridge.cv2_to_imgmsg(compressed_image, "bgr8")
            self.debug_image_publisher.publish(debug_msg)
            
            # 6. 只在需要时发布掩码图像
            if self.show_mask:
                mask_msg = self.bridge.cv2_to_imgmsg(display_mask, "mono8")
                self.mask_image_publisher.publish(mask_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing debug images: {e}')
    
    def calculate_steering(self, center_line, frame_width):
        # 使用右线的位置、斜率和曲率计算转向
        if self.right_line:
            # 1. 基于位置的基础转向
            right_offset = (self.right_line[0] - frame_width/2) / (frame_width/2)
            target_position = self.right_line_target_position
            position_steering = -(right_offset - target_position) * self.right_line_steering_gain
            
            # 2. 基于斜率的预测性转向
            # 斜率为正表示线向右倾斜，机器人应该右转
            # 斜率为负表示线向左倾斜，机器人应该左转
            slope_steering = -self.right_line_slope * self.slope_gain
            
            # 3. 基于曲率的补充转向
            # 曲率表示线的弯曲程度，可以用来预测转弯的幅度
            curvature_steering = -self.right_line_curvature * self.curvature_gain
            
            # 4. 计算综合转向值
            # 可以根据实际情况调整各部分的权重
            position_weight = self.position_weight
            slope_weight = self.slope_weight
            curvature_weight = self.curvature_weight
            
            steering = (position_weight * position_steering + 
                        slope_weight * slope_steering + 
                        curvature_weight * curvature_steering)
            
            # 添加调试信息
            self.get_logger().info(f"Right line offset: {right_offset:.2f}, target: {target_position:.2f}")
            self.get_logger().info(f"Slope: {self.right_line_slope:.2f}, Curvature: {self.right_line_curvature:.2f}")
            self.get_logger().info(f"Position steering: {position_steering:.2f}, Slope steering: {slope_steering:.2f}, Curvature steering: {curvature_steering:.2f}")
            
            self.last_steering_value = steering
            self.get_logger().info(f"Combined steering: {self.last_steering_value:.2f}")
            return self.last_steering_value
        
        # 如果没有检测到右线，处理与之前相同
        else:
            decay_factor = 0.9
            self.last_steering_value *= decay_factor
            
            # 如果长时间没有检测到右线，可以尝试向右转以寻找线条
            if abs(self.last_steering_value) < 0.1:
                self.last_steering_value = -0.2  # 向右转以寻找线条
                self.get_logger().warn("No right yellow line detected for a while, turning right to search")
            else:
                self.get_logger().warn("No right yellow line detected, using decayed steering: {:.2f}".format(self.last_steering_value))
            
            return self.last_steering_value
    
    def start_following(self):
        self.active = True
        self.get_logger().info("黄线循迹已启动")
    
    def stop_following(self):
        self.active = False
        self.get_logger().info("黄线循迹已停止")

    def get_steering_value(self):
        # 返回最近计算的转向值
        return self.last_steering_value

    def has_both_lines(self):
        """
        判断是否检测到右线
        """
        return self.right_line is not None

    def update_roi_params(self, height_ratio=None, width_ratio=None, vertical_offset=None):
        """
        动态更新ROI参数
        
        参数:
            height_ratio: ROI高度占图像高度的比例 (0.0-1.0)
            width_ratio: ROI宽度占图像宽度的比例 (0.0-1.0)
            vertical_offset: ROI垂直偏移量，相对于图像高度的比例 (0.0-1.0)
        """
        if height_ratio is not None:
            self.roi_height_ratio = max(0.0, min(1.0, height_ratio))
            self.get_logger().info(f"Updated ROI height ratio: {self.roi_height_ratio:.2f}")
        
        if width_ratio is not None:
            self.roi_width_ratio = max(0.0, min(1.0, width_ratio))
            self.get_logger().info(f"Updated ROI width ratio: {self.roi_width_ratio:.2f}")
        
        if vertical_offset is not None:
            self.roi_vertical_offset = max(0.0, min(1.0, vertical_offset))
            self.get_logger().info(f"Updated ROI vertical offset: {self.roi_vertical_offset:.2f}")

    def update_yellow_hsv_range(self, h_min=None, h_max=None, s_min=None, s_max=None, v_min=None, v_max=None):
        """
        动态更新黄色的HSV范围
        
        参数:
            h_min, h_max: 色调范围 (0-179)
            s_min, s_max: 饱和度范围 (0-255)
            v_min, v_max: 亮度范围 (0-255)
        """
        current_lower = self.yellow_lower
        current_upper = self.yellow_upper
        
        if h_min is not None:
            self.yellow_lower[0] = max(0, min(179, h_min))
        if s_min is not None:
            self.yellow_lower[1] = max(0, min(255, s_min))
        if v_min is not None:
            self.yellow_lower[2] = max(0, min(255, v_min))
        
        if h_max is not None:
            self.yellow_upper[0] = max(0, min(179, h_max))
        if s_max is not None:
            self.yellow_upper[1] = max(0, min(255, s_max))
        if v_max is not None:
            self.yellow_upper[2] = max(0, min(255, v_max))
        
        self.get_logger().info(f"Updated yellow HSV range: Lower={self.yellow_lower}, Upper={self.yellow_upper}")

    def update_right_line_params(self, target_position=None, steering_gain=None, adaptive_roi=None):
        """
        更新右线跟踪参数
        
        参数:
            target_position: 右线目标位置 (0.0-1.0，0.0表示图像中心，1.0表示最右侧)
            steering_gain: 转向增益系数
            adaptive_roi: 是否启用自适应ROI
        """
        if target_position is not None:
            self.right_line_target_position = max(0.0, min(1.0, target_position))
            self.get_logger().info(f"Updated right line target position: {self.right_line_target_position:.2f}")
        
        if steering_gain is not None:
            self.right_line_steering_gain = max(0.5, min(5.0, steering_gain))
            self.get_logger().info(f"Updated right line steering gain: {self.right_line_steering_gain:.2f}")
        
        if adaptive_roi is not None:
            self.adaptive_roi = adaptive_roi
            self.get_logger().info(f"Updated adaptive ROI: {self.adaptive_roi}")

    def update_control_weights(self, position_weight=None, slope_weight=None, curvature_weight=None, 
                               slope_gain=None, curvature_gain=None):
        """
        更新控制算法中各因素的权重
        
        参数:
            position_weight: 位置控制的权重
            slope_weight: 斜率控制的权重
            curvature_weight: 曲率控制的权重
            slope_gain: 斜率增益
            curvature_gain: 曲率增益
        """
        if position_weight is not None:
            self.position_weight = max(0.0, min(1.0, position_weight))
        
        if slope_weight is not None:
            self.slope_weight = max(0.0, min(1.0, slope_weight))
        
        if curvature_weight is not None:
            self.curvature_weight = max(0.0, min(1.0, curvature_weight))
        
        # 确保三个权重之和为1
        total = self.position_weight + self.slope_weight + self.curvature_weight
        if total > 0:
            self.position_weight /= total
            self.slope_weight /= total
            self.curvature_weight /= total
        
        if slope_gain is not None:
            self.slope_gain = max(0.0, min(5.0, slope_gain))
        
        if curvature_gain is not None:
            self.curvature_gain = max(0.0, min(3.0, curvature_gain))
        
        self.get_logger().info(f"Updated control weights: Position={self.position_weight:.2f}, "
                              f"Slope={self.slope_weight:.2f}, Curvature={self.curvature_weight:.2f}")
        self.get_logger().info(f"Updated gains: Slope={self.slope_gain:.2f}, Curvature={self.curvature_gain:.2f}")

def main(args=None):
    rclpy.init(args=args)
    line_follower = YellowLineFollower()
    
    try:
        rclpy.spin(line_follower)
    except KeyboardInterrupt:
        line_follower.get_logger().info('KeyboardInterrupt received, shutting down Yellow Line Follower.')
    except Exception as e:
        line_follower.get_logger().error(f'Unexpected error: {e}')
    finally:
        # 清理资源
        line_follower.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 