#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
import numpy as np


class GreenArrowScanner(Node):
    def __init__(self):
        super().__init__('green_arrow_scanner')

        # 是否处于扫描激活状态
        self.active = False
        # 箭头方向结果，'left' 或 'right' 或 None
        self.arrow_direction = None

        # 声明并获取相机话题
        camera_topic = self.declare_parameter(
            'camera_topic',
            '/rgb_camera/image_raw'  # 你可以改成实际使用的图像话题
        ).value

        # 订阅图像消息
        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            qos_profile_sensor_data
        )
        self.subscription  # 防止被垃圾回收

        # 声明并获取是否显示图像的参数（适用于可视化或调试）
        self.show_image = self.declare_parameter('show_image', True).value

        # CVBridge 用于转换 ROS 图像消息
        self.bridge = CvBridge()

        self.get_logger().info('Green Arrow Scanner node initialized on topic: %s' % camera_topic)

    def image_callback(self, msg):
        """
        订阅回调函数：从相机获取图像后，如果处于激活状态，执行箭头检测。
        """
        if not self.active:
            return

        try:
            # 转换 ROS 图像消息为 OpenCV 图像
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f'CV Bridge error: {e}')
            return

        # 执行箭头检测
        self.detect_green_arrow(cv_image)

        # 如果需要显示图像窗口，可在这里添加显示逻辑
        if self.show_image:
            try:
                cv2.imshow("Green Arrow Detection", cv_image)
                cv2.waitKey(1)
            except Exception as e:
                self.get_logger().error(f'Error displaying image: {e}')

    def detect_green_arrow(self, frame):
        """
        检测图像中的绿色箭头，并判断箭头指向方向。
        """
        # 转换为 HSV 空间，便于分割绿色
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 下面是一个常见的绿色范围示例，可根据实际环境光线进行调整
        # lower_green = np.array([35, 100, 50])   # 例如：H=35, S=100, V=50
        # upper_green = np.array([85, 255, 255]) # 例如：H=85, S=255, V=255
        #
        # 也有人用 (40~70, 100~255, 50~255)，需要根据实际做微调
        lower_green = np.array([35, 100, 50])
        upper_green = np.array([85, 255, 255])

        # 通过阈值提取绿色区域
        mask = cv2.inRange(hsv, lower_green, upper_green)

        # 去除噪点：先形态学开运算再闭运算（可按需调整）
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # 在 mask 中寻找轮廓
        contours, hierarchy = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            self.get_logger().info("未检测到绿色箭头。")
            self.arrow_direction = None
            return

        # 假设只有一个最大的绿色箭头，也可以根据需求选择所有轮廓进行过滤
        largest_contour = max(contours, key=cv2.contourArea)

        # 如果轮廓太小，可能不是箭头
        area_threshold = 500  # 根据实际纸张大小或距离调整
        if cv2.contourArea(largest_contour) < area_threshold:
            self.get_logger().info("检测到的绿色物体太小，可能不是箭头。")
            self.arrow_direction = None
            return

        # 使用最小包围矩形来分析方向；或者可以直接拟合多边形判定箭头形状
        rect = cv2.minAreaRect(largest_contour)
        box = cv2.boxPoints(rect)
        box = np.int0(box)

        # 计算矩形的角度
        # rect[2] 表示角度，可能需要根据实际情况调试
        angle = rect[2]
        
        # OpenCV中，minAreaRect 返回的 angle 范围一般是 [-90, 0)
        # 如果矩形近似水平时，angle ~ 0 或 -90；需要按照实际箭头形状加以判断
        
        # 简易判断策略：提取箭头轮廓最左和最右的 x 坐标，哪个距离质心更远来判断指向
        M = cv2.moments(largest_contour)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])  # 质心X坐标
            # 找到最左和最右的点
            leftmost_point = tuple(largest_contour[largest_contour[:, :, 0].argmin()][0])
            rightmost_point = tuple(largest_contour[largest_contour[:, :, 0].argmax()][0])

            # 看哪个点离质心更远
            dist_left = abs(leftmost_point[0] - cx)
            dist_right = abs(rightmost_point[0] - cx)

            # 如果最右侧点离质心更远，说明箭头是向右
            # 如果最左侧点离质心更远，说明箭头是向左
            if dist_right > dist_left:
                self.arrow_direction = 'right'
            else:
                self.arrow_direction = 'left'
        else:
            # 如果质心计算异常，就不做判断
            self.arrow_direction = None
        
        if self.arrow_direction is not None:
            self.get_logger().info(f"检测到绿色箭头，方向：{self.arrow_direction}")
        else:
            self.get_logger().info("检测到绿色箭头，但无法判断方向。")

    def start_scanning(self):
        """
        开始扫描绿色箭头。
        """
        self.active = True
        self.get_logger().info("绿色箭头扫描已启动。")

    def stop_scanning(self):
        """
        停止扫描绿色箭头。
        """
        self.active = False
        self.get_logger().info("绿色箭头扫描已停止。")

    def get_arrow_direction(self):
        """
        获取检测到的箭头方向：'left' / 'right' / None
        """
        return self.arrow_direction


def main(args=None):
    rclpy.init(args=args)
    green_arrow_scanner = GreenArrowScanner()
    try:
        rclpy.spin(green_arrow_scanner)
    except KeyboardInterrupt:
        green_arrow_scanner.get_logger().info('KeyboardInterrupt received, shutting down Green Arrow Scanner.')
    except Exception as e:
        green_arrow_scanner.get_logger().error(f'Unexpected error: {e}')
    finally:
        green_arrow_scanner.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
