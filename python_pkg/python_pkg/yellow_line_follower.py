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
        self.Flag = 0
        self.sync = False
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
        
        # ROI参数（感兴趣区域）：两侧共享相同的高度比例、宽度比例和垂直偏移
        self.roi_height_ratio = 0.3   # ROI高度占图像高度的比例
        self.roi_width_ratio = 0.4    # 左右各自ROI宽度占图像宽度的比例（左右ROI合计约0.8）
        self.roi_vertical_offset = 0.1  # ROI垂直偏移（从底部向上的比例）
        
        # 跟踪参数
        self.turning_gain = 1.2   # 转向增益
        self.lateral_gain = 0.5   # 横向平移增益

    def update_roi_params(self, height_ratio=None, width_ratio=None, vertical_offset=None):
        """更新ROI参数"""
        if height_ratio is not None:
            self.roi_height_ratio = height_ratio
        if width_ratio is not None:
            self.roi_width_ratio = width_ratio
        if vertical_offset is not None:
            self.roi_vertical_offset = vertical_offset
        self.get_logger().info(f'更新ROI参数: 高度比={self.roi_height_ratio}, 宽度比={self.roi_width_ratio}, 垂直偏移={self.roi_vertical_offset}')

    def update_line_params(self, turning_gain=None, lateral_gain=None):
        """更新跟踪参数"""
        if turning_gain is not None:
            self.turning_gain = turning_gain
        if lateral_gain is not None:
            self.lateral_gain = lateral_gain
        self.get_logger().info(f'更新跟踪参数: 转向增益={self.turning_gain}, 横向增益={self.lateral_gain}')

    def process_roi(self, roi, side='right'):
        """
        处理单边ROI，返回检测到的轮廓中心x坐标（局部ROI坐标）及拟合直线的角度（弧度）。
        side参数用于日志区分左右
        """
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.yellow_lower, self.yellow_upper)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best_contour = None
        min_distance = float('inf')
        best_cx = None
        best_angle = None

        roi_height, roi_width = roi.shape[:2]
        # 定义ROI底部中心点坐标
        bottom_center = (roi_width / 2, roi_height)
        
        if contours:
            for contour in contours:
                M = cv2.moments(contour)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    # 计算从ROI底部中心到轮廓中心的距离
                    distance = ((cx - bottom_center[0]) ** 2 + (cy - bottom_center[1]) ** 2) ** 0.5
                    if distance < min_distance:
                        min_distance = distance
                        best_contour = contour
                        best_cx = cx
            # 如果找到轮廓且至少有两个点，则拟合直线获取角度
            if best_contour is not None and len(best_contour) >= 2:
                [vx, vy, x0, y0] = cv2.fitLine(best_contour, cv2.DIST_L2, 0, 0.01, 0.01)
                best_angle = float(np.arctan(vy / vx))
                # 绘制检测结果到ROI上（方便可视化）
                cv2.circle(roi, (best_cx, int(y0)), 5, (0, 0, 255), -1)
                cv2.drawContours(roi, [best_contour], 0, (0, 255, 0), 2)
                lefty = int((-x0 * vy / vx) + y0)
                righty = int(((roi_width - x0) * vy / vx) + y0)
                cv2.line(roi, (roi_width - 1, righty), (0, lefty), (255, 0, 0), 2)
                self.get_logger().info(f"{side.capitalize()}线检测: cx={best_cx}, angle={best_angle:.2f} rad")
        else:
            self.get_logger().warning(f"未检测到{side}侧黄线")
        
        return best_cx, best_angle, roi

    def image_callback(self, msg):
        if not self.active:
            return
            
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f'CV Bridge错误: {e}')
            return

        height, width = cv_image.shape[:2]
        roi_height = int(height * self.roi_height_ratio)
        roi_y = int(height - roi_height)
        
        # 分别计算左右ROI
        roi_width = int(width * self.roi_width_ratio)
        # 左ROI从图像左边界开始
        left_roi_x = 0
        left_roi = cv_image[roi_y:roi_y+roi_height, left_roi_x:left_roi_x+roi_width]
        # 右ROI从图像右边界开始
        right_roi_x = width - roi_width
        right_roi = cv_image[roi_y:roi_y+roi_height, right_roi_x:width]
        
        # 分别处理左右ROI
        left_cx, left_angle, left_roi_vis = self.process_roi(left_roi, side='left')
        right_cx, right_angle, right_roi_vis = self.process_roi(right_roi, side='right')
        
        # 将处理后的ROI图像绘制回原图，便于调试显示
        cv_image[roi_y:roi_y+roi_height, left_roi_x:left_roi_x+roi_width] = left_roi_vis
        cv_image[roi_y:roi_y+roi_height, right_roi_x:width] = right_roi_vis
        # 绘制左右ROI的边框
        cv2.rectangle(cv_image, (left_roi_x, roi_y), (left_roi_x+roi_width, roi_y+roi_height), (0, 255, 255), 2)
        cv2.rectangle(cv_image, (right_roi_x, roi_y), (width, roi_y+roi_height), (0, 255, 255), 2)
        
        # 根据检测结果计算横向和平移控制以及转向控制
        # 机器人期望处于左右黄线中间
        image_center = width / 2
        lateral_control = 0.0
        steering_control = 0.0
        self.Flag = 0
        self.sync = False
        while self.Flag == 0:
            # 两侧均检测到
            if left_cx is not None and right_cx is not None:
                # 计算左右线的绝对水平坐标
                left_line_abs = left_cx  # 左ROI的起始点为0
                right_line_abs = right_roi_x + right_cx
                desired_center = (left_line_abs + right_line_abs) / 2
                # 归一化误差[-1, 1]
                lateral_error = (desired_center - image_center) / (image_center)
                lateral_control = lateral_error * self.lateral_gain
                # 转向控制取两侧线角度的平均值
                steering_control = ((left_angle if left_angle is not None else 0.0) + 
                                    (right_angle if right_angle is not None else 0.0)) / 2.0 * self.turning_gain
                self.Flag = 1
            # 只有左侧检测到
            elif left_cx is not None:
                left_line_abs = left_cx
                # 假定右侧缺失时，右侧线位置位于图像最右侧
                right_line_abs = width
                desired_center = (left_line_abs + right_line_abs) / 2
                lateral_error = (desired_center - image_center) / (image_center)
                lateral_control = lateral_error * self.lateral_gain
                steering_control = left_angle * self.turning_gain if left_angle is not None else 0.0
                self.Flag = 2
            # 只有右侧检测到
            elif right_cx is not None:
                right_line_abs = right_roi_x + right_cx
                # 假定左侧缺失时，左侧线位置位于图像最左侧
                left_line_abs = 0
                desired_center = (left_line_abs + right_line_abs) / 2
                lateral_error = (desired_center - image_center) / (image_center)
                lateral_control = lateral_error * self.lateral_gain
                steering_control = right_angle * self.turning_gain if right_angle is not None else 0.0
                self.Flag = 3
            else:
                # 如果两侧均未检测到，则控制信号为0
                self.get_logger().warning("两侧黄线均未检测到，保持当前状态。")
                self.Flag = 4
            # 更新控制信号
            with self.steering_lock:
                self.steering_value = steering_control
            with self.lateral_lock:
                self.lateral_value = lateral_control
            self.get_logger().info(f'当前状态: {self.Flag}')
            #self.get_logger().info(f'综合控制信号: 转向控制={steering_control:.2f}, 横向控制={lateral_control:.2f}')
            self.sync = True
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
