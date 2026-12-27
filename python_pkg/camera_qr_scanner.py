#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
from pyzbar.pyzbar import decode
import numpy as np
from rclpy.qos import qos_profile_sensor_data

class QRCodeScanner(Node):
    def __init__(self):
        super().__init__('qr_code_scanner')
        self.qr_data = None
        self.active = False
        # 订阅相机图像话题，可通过参数配置
        camera_topic = self.declare_parameter('camera_topic', '/rgb_camera/image_raw').value
        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            qos_profile=qos_profile_sensor_data)
        self.subscription  # 防止被垃圾回收
        self.bridge = CvBridge()
        self.get_logger().info('QR Code scanner node initialized on topic: %s' % camera_topic)

        # 参数化图像显示开关，适合无头环境
        self.show_image = self.declare_parameter('show_image', True).value

    def image_callback(self, msg):
        if not self.active:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f'CV Bridge error: {e}')
            return

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
        enhanced = clahe.apply(gray)

        # 尝试多种预处理方式
        decoded_objects = decode(enhanced)
        if not decoded_objects:
            self.get_logger().info("No QR code found with CLAHE, trying raw gray image.")
            decoded_objects = decode(gray)
        if not decoded_objects:
            self.get_logger().info("No QR code found in gray image, trying adaptive thresholding.")
            binary = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, 
                                            cv2.THRESH_BINARY, 11, 2)
            decoded_objects = decode(binary)
        if not decoded_objects:
            self.get_logger().info("No QR code found with adaptive thresholding, trying Gaussian blur.")
            blurred = cv2.GaussianBlur(gray, (3, 3), 0)
            decoded_objects = decode(blurred)

        # 调试输出检测到的二维码个数
        self.get_logger().info(f"Total decoded objects: {len(decoded_objects)}")
        if decoded_objects:
            for obj in decoded_objects:
                self.get_logger().info("Inside for loop processing an object")
                try:
                    qr_data = obj.data.decode('utf-8')
                    self.qr_data = qr_data
                except Exception as e:
                    self.get_logger().error(f'Error decoding QR data: {e}')
                    continue
                self.get_logger().info("Image callback triggered")
                self.get_logger().info(f'QR Code detected: {qr_data}')
        """
        if self.show_image:
            try:
                cv2.imshow("Enhanced", enhanced)
                cv2.waitKey(1)
            except Exception as e:
                self.get_logger().error(f'Error displaying image: {e}')
        """
    def GetQRData(self):
        return self.qr_data

    def stop_scanning(self):
        self.active = False
        self.get_logger().info("QR码扫描已停止")  

        
    def start_scanning(self):
        self.active = True
        self.get_logger().info("QR码扫描已启动")  
        
def main(args=None):
    rclpy.init(args=args)
    qr_scanner = QRCodeScanner()
    try:
        rclpy.spin(qr_scanner)
    except KeyboardInterrupt:
        qr_scanner.get_logger().info('KeyboardInterrupt received, shutting down QR Code scanner.')
    except Exception as e:
        qr_scanner.get_logger().error(f'Unexpected error: {e}')
    finally:
        # 清理资源
        qr_scanner.destroy_node()
        rclpy.shutdown()
        # 关闭所有OpenCV窗口
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
