'''
This demo shows the communication interface of MR813 motion control board based on LCM.

Dependency:

- robot_control_cmd_lcmt.py

- robot_control_response_lcmt.py

'''

import lcm
import sys
import os
import time
import logging
from threading import Thread, Lock

import rclpy
from .robot_control_cmd_lcmt import robot_control_cmd_lcmt
from .robot_control_response_lcmt import robot_control_response_lcmt
from .camera_qr_scanner import QRCodeScanner
from .yellow_line_follower import YellowLineFollower
from .camera_greenarrow_scanner import GreenArrowScanner
# Configure logging for debugging output
logging.basicConfig(
    level=logging.DEBUG,
    format="%(asctime)s [%(levelname)s] %(threadName)s: %(message)s"
)
logger = logging.getLogger(__name__)

def main():
    # 初始化ROS
    if not rclpy.ok():
        rclpy.init()
    # 定义超时变量
    timeout = 10  # 设置10秒超时
    # 创建QR码扫描器节点
    qr_scanner = QRCodeScanner()
    # 创建黄线循迹节点
    line_follower = YellowLineFollower()
    # creat arrow scanner node
    arrow_scanner = GreenArrowScanner()
    # 配置右线跟踪参数
    # 创建执行器并添加节点
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(qr_scanner)
    executor.add_node(line_follower)  # 添加黄线循迹节点到执行器
    executor.add_node(arrow_scanner)
    # 在单独线程中运行执行器
    ros_thread = Thread(target=executor.spin, daemon=True, name="ROS_Executor")
    ros_thread.start()
    logger.debug("ROS nodes started in separate thread.")

    # 创建机器人控制对象
    Ctrl = Robot_Ctrl()
    Ctrl.run()
    msg = robot_control_cmd_lcmt()

    try:
        # First command: Recovery stand
        msg.mode = 12  # Recovery stand
        msg.gait_id = 0
        msg.life_count += 1  # 1
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(12, 0):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # 1
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        # Second command: Turn with gait_id 10, duration 1000
        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 1000    
        msg.vel_des = [1.2, 0, 0]  
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # 1
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")
        # Third command: Turn with gait_id 10, duration 1800
        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 1500    
        msg.vel_des = [0, 0, -1.2]  # 转向
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # 1
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        # 开始扫描二维码
        qr_scanner.start_scanning()
        start_time = time.time()
        logger.debug("GetQRData: %s",qr_scanner.GetQRData())
        # 循环等待直到收到QR码数据或超时
        QR = 0
        while not QR:
            time.sleep(0.1)  # 添加小暂停以防止CPU过载
            QR =  qr_scanner.GetQRData()
            if time.time() - start_time > timeout:
                logger.warning("等待QR码超时")
                break
        qr_scanner.stop_scanning()    
        if QR == "A-2":
            # Fourth command: Stand with gait_id 0, duration 1000
            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1560    
            msg.vel_des = [1.3, 0, 0]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")

            else:
                logger.error("Timeout waiting for Recovery Stand response.")
                time.sleep(1.5)
            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # 1
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1500    
            msg.vel_des = [0, 0, -1.2]  # 转向
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")        

            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # 1
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1200    
            msg.vel_des = [1.2, 0, 0]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # 1
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1500    
            msg.vel_des = [0, 0, -1.2]  # 转向
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")        

            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # 1
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 900    
            msg.vel_des = [1.2, 0, 0]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")


            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # 1
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 3000    
            msg.vel_des = [0, 0, -1.2]  # 转向
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")


            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # 1
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 7    # PureDamper
            msg.gait_id = 0
            msg.life_count += 1
            logger.debug("Sending PureDamper command (final action): mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(7, 0):
                logger.debug("PureDamper command finished.")
            else:
                logger.error("Timeout waiting for PureDamper response.")
                
            msg.mode = 12  # Recovery stand
            msg.gait_id = 0
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(12, 0):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1000    
            msg.vel_des = [1.2, 0, 0]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            
            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")


            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1540    
            msg.vel_des = [0, 0, 1.2]  # 转向
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1200    
            msg.vel_des = [1.2, 0, 0]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            
            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1600    	
            msg.vel_des = [0, 0, 1.2]  # 转向
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
            
            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 2050    	
            msg.vel_des = [1.2, 0, 0]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 1530    	
            msg.vel_des = [0, 0, -1.2]  # 转向
            msg.rpy_des = [0 , -0.25, 0]
            msg.pos_des = [0, 0, 0.2]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

            msg.mode = 11  # Recovery stand
            msg.gait_id = 1
            msg.life_count += 1  # Command will take effect when life_count update
            logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 1):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 650    	
        msg.vel_des = [1.2, 0, 0]
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 3800    	
        msg.vel_des = [0.6, 0, 1.1]  # 转向
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 900    	
        msg.vel_des = [1.2, 0, 0]
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 4500    	
        msg.vel_des = [0.6, 0, -1.1]  # 转向
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")  

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 900    	
        msg.vel_des = [1.2, 0, 0]
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 4400    	
        msg.vel_des = [0.6, 0, 1.1]  # 转向
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")              

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 900    	
        msg.vel_des = [0, 0, -1.2]  # 转向
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")              

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 600    	
        msg.vel_des = [1.2, 0, 0]  # 前进
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 700    	
        msg.vel_des = [0, 0, -1.2]  # 转向
        msg.rpy_des = [0 , -0.25, 0]
        msg.pos_des = [0, 0, 0.2]
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 10):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        msg.mode = 11  # Recovery stand
        msg.gait_id = 1
        msg.life_count += 1  # Command will take effect when life_count update
        logger.debug("Sending Recovery Stand command: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(11, 1):
            logger.debug("Recovery Stand command finished.")
        else:
            logger.error("Timeout waiting for Recovery Stand response.")

        # 开始扫描二维码
        arrow_scanner.start_scanning()
        start_time = time.time()
        logger.debug("GetDirection: %s",arrow_scanner.get_arrow_direction())
        # 循环等待直到等到数据或超时
        Direction = 0
        while not Direction:
            time.sleep(0.1)  # 添加小暂停以防止CPU过载
            Direction =  arrow_scanner.get_arrow_direction()
            if time.time() - start_time > timeout:
                logger.warning("等待检测超时")
                break
        arrow_scanner.stop_scanning()    
        if Direction == 'right':
            msg.mode = 11
            msg.gait_id = 10
            msg.life_count += 1
            msg.duration = 4400    	
            msg.vel_des = [0.6, 0, 0]  # 转向
            msg.rpy_des = [0 , -0.25, 0]
            msg.pos_des = [0, 0, 0.2]
            msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
            logger.debug("Sending Turn command 2: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
            Ctrl.Send_cmd(msg)
            if Ctrl.Wait_finish(11, 10):
                logger.debug("Recovery Stand command finished.")
            else:
                logger.error("Timeout waiting for Recovery Stand response.")
        '''
        msg.mode = 11
        msg.gait_id = 10
        msg.life_count += 1
        msg.duration = 1000    	
        msg.vel_des = [1.2, 0, 0.4]  	
        msg.step_height = [0.01, 0.01]  # ground clearness of swing leg
        logger.debug("Sending Turn command 1: mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        '''
        # # 在需要启动黄线循迹的地方
        # logger.debug("准备启动黄线循迹")
        # line_follower.start_following()  # 启动黄线循迹
        # start_time = time.time()
        # logger.debug("开始循迹循环，计划持续20秒")
        # while time.time() - start_time < 50:
        #     try:
        #         if line_follower.sync:
        #             if msg.life_count > 127:
        #                 msg.life_count = 1
        #             else:
        #                 msg.life_count += 1
        #             # 获取转向值和左右平移值
        #             steering = line_follower.get_steering_value()
        #             lateral_value = line_follower.get_lateral_value()
        #             # 设置前进速度和横向速度
        #             forward_speed = 0.6  # 可以根据需要调整
        #             # 限制横向速度在-0.55到0.55之间
        #             lateral_value = max(-0.55, min(lateral_value, 0.55))
        #             # 限制转向角度在-2.55到2.55之间
        #             steering = max(-2.55, min(steering, 2.55))
        #             # 设置机器人速度
        #             msg.vel_des = [forward_speed, lateral_value, steering]
        #             logger.debug(f"Following right yellow line: forward={forward_speed:.2f}, lateral={lateral_value:.2f}, turn={steering:.2f}")
        #             line_follower.sync = False
        #             # 如果life_count大于127，则重置为1，否则累加1
        #         else:
        #             msg.mode = 11
        #             msg.gait_id = 10
        #             msg.duration = 0
        #             msg.step_height = [0.01, 0.01]
        #             msg.vel_des = [0, 0, 0]
        #             msg.rpy_des = [0, 0.3, 0]
        #             msg.pos_des = [0, 0, 0.28]
        #     except Exception as e:
        #         logger.error(f"循迹过程中发生错误: {e}")
        # msg.life_count = 1
        # logger.debug("停止黄线循迹")
        # line_follower.stop_following()
        # Final command: PureDamper (趴下)
        msg.mode = 7    # PureDamper
        msg.gait_id = 0
        msg.life_count += 1
        logger.debug("Sending PureDamper command (final action): mode=%d, gait_id=%d, life_count=%d", msg.mode, msg.gait_id, msg.life_count)
        Ctrl.Send_cmd(msg)
        if Ctrl.Wait_finish(7, 0):
            logger.debug("PureDamper command finished.")
        else:
            logger.error("Timeout waiting for PureDamper response.")

    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt received, shutting down.")
    finally:
        # 确保停止黄线循迹
        line_follower.stop_following()
        # 清理资源
        Ctrl.quit()
        rclpy.shutdown()
        ros_thread.join()
        qr_scanner.destroy_node()
        line_follower.destroy_node()  # 销毁黄线循迹节点
        logger.debug("ROS nodes and executor successfully shut down.")
        sys.exit()

class Robot_Ctrl(object):
    def __init__(self):
        self.rec_thread = Thread(target=self.rec_responce, name="LCM_Receiver")
        self.send_thread = Thread(target=self.send_publish, name="LCM_Sender")
        self.lc_r = lcm.LCM("udpm://239.255.76.67:7670?ttl=255")
        self.lc_s = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
        self.cmd_msg = robot_control_cmd_lcmt()
        self.rec_msg = robot_control_response_lcmt()
        self.send_lock = Lock()
        self.delay_cnt = 0
        self.mode_ok = 0
        self.gait_ok = 0
        self.runing = True

    def run(self):
        self.lc_r.subscribe("robot_control_response", self.msg_handler)
        logger.debug("Subscribed to robot_control_response channel.")
        self.send_thread.start()
        self.rec_thread.start()
        logger.debug("LCM sender and receiver threads started.")

    def msg_handler(self, channel, data):
        try:
            self.rec_msg = robot_control_response_lcmt().decode(data)
            #logger.debug("Received response: mode=%d, gait_id=%d, order_process_bar=%d",
            #self.rec_msg.mode, self.rec_msg.gait_id, self.rec_msg.order_process_bar)
            if self.rec_msg.order_process_bar >= 95:
                self.mode_ok = self.rec_msg.mode
                self.gait_ok = self.rec_msg.gait_id
            else:
                self.mode_ok = 0
                self.gait_ok = 0
        except Exception as e:
            logger.error("Error decoding LCM message: %s", str(e))

    def rec_responce(self):
        while self.runing:
            try:
                self.lc_r.handle()
            except Exception as e:
                logger.error("Error handling LCM receive: %s", str(e))
            time.sleep(0.002)

    def Wait_finish(self, mode, gait_id):
        count = 0
        while self.runing and count < 4000:  # 10s timeout
            if self.mode_ok == mode and self.gait_ok == gait_id:
                # logger.debug("Wait_finish condition met: mode_ok=%d, gait_ok=%d", self.mode_ok, self.gait_ok)
                return True
            if count % 100 == 0:
                logger.debug("Waiting for response... (iteration %d), current mode_ok=%d, gait_ok=%d", count, self.mode_ok, self.gait_ok)
            time.sleep(0.005)
            count += 1
        logger.warning("Wait_finish timeout after %d iterations", count)
        return False

    def send_publish(self):
        while self.runing:
            with self.send_lock:
                if self.delay_cnt > 20:  # Heartbeat signal 10HZ; maintain heartbeat when life count is not updated
                    try:
                        self.lc_s.publish("robot_control_cmd", self.cmd_msg.encode())
                        #logger.debug("Published command: mode=%d, gait_id=%d, life_count=%d",
                        # self.cmd_msg.mode, self.cmd_msg.gait_id, self.cmd_msg.life_count)
                    except Exception as e:
                        logger.error("Error publishing command: %s", str(e))
                    self.delay_cnt = 0
                self.delay_cnt += 1
            time.sleep(0.005)

    def Send_cmd(self, msg):
        with self.send_lock:
            self.delay_cnt = 50
            self.cmd_msg = msg
            #logger.debug("Send_cmd updated command: mode=%d, gait_id=%d, life_count=%d",
            # msg.mode, msg.gait_id, msg.life_count)

    def quit(self):
        self.runing = False
        logger.debug("Shutting down Robot_Ctrl threads...")
        self.rec_thread.join()
        self.send_thread.join()
        logger.debug("Robot_Ctrl threads successfully stopped.")

    # Main function
    if __name__ == '__main__':
        main()
