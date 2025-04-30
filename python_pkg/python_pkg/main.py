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
from threading import Thread, Lock, Timer
import toml
import math

import rclpy
from Lcm_Struct.robot_control_cmd_lcmt import robot_control_cmd_lcmt
from Lcm_Struct.robot_control_response_lcmt import robot_control_response_lcmt
from .camera_qr_scanner import QRCodeScanner
from .yellow_line_follower import DualBoundaryFollower
from .camera_greenarrow_scanner import GreenArrowScanner
from .robot_localization_lcm_listener import LCMListener
from .lcm_status import LcmStatus

# Configure logging for debugging output
logging.basicConfig(
    level=logging.DEBUG,
    format="%(asctime)s [%(levelname)s] %(threadName)s: %(message)s"
)

logger = logging.getLogger(__name__)

Timer_Flag = False

def main():
    global Timer_Flag
    # 初始化ROS
    if not rclpy.ok():
        rclpy.init()
    # 定义超时变量
    timeout = 20  # 设置10秒超时
    # 创建QR码扫描器节点
    qr_scanner = QRCodeScanner()
    # 创建黄线循迹节点
    line_follower = DualBoundaryFollower()
    steering_value = 0.0
    lateral_value = 0.0
    # creat arrow scanner node
    green_arrow_scanner = GreenArrowScanner()
    # 配置右线跟踪参数
    # 创建执行器并添加节点
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(qr_scanner)
    executor.add_node(line_follower)  # 添加黄线循迹节点到执行器
    executor.add_node(green_arrow_scanner)
    # 在单独线程中运行执行器
    ros_thread = Thread(target=executor.spin, daemon=True, name="ROS_Executor")

    ros_thread.start()
    Lcm_Listener = LCMListener()
    lcm_status = LcmStatus()
    lcm_status.run()
    logger.debug("ROS nodes started in separate thread.")
    # 创建机器人控制对象
    Ctrl = Robot_Ctrl()
    init_angle = 0.0
    fix = init_angle - Lcm_Listener.y
    fix_cos = math.cos(fix/180*math.pi)
    def act(num):
        while lcm_status.rec_msg.order_process_bar == 100:
            Ctrl.update_and_publish(num)
        while lcm_status.rec_msg.order_process_bar < 100:
            Ctrl.update_and_publish(num)
    def exe(num,time):
        global Timer_Flag
        timer = Timer(time, Timer_task)  # 创建一个10秒后执行的Timer对象
        timer.start()  # 启动Timer对象
        while not Timer_Flag:
            Ctrl.update_and_publish(num)
        Timer_Flag = False
    def exe_steering(duration):
        global Timer_Flag
        timer = Timer(duration, Timer_task)  # 创建一个10秒后执行的Timer对象
        timer.start()  # 启动Timer对象
        while not Timer_Flag:
            time.sleep(0.01)
            steering_value = line_follower.get_steering_value()
            steering_value = max(min(steering_value,2.5),-2.5)
            print(f"steering_value:{steering_value},lateral_value:{lateral_value}")
            Ctrl.pid_steering_publish(-steering_value)
        Timer_Flag = False   
    def exe_lateral(duration):
        global Timer_Flag
        timer = Timer(duration, Timer_task)  # 创建一个10秒后执行的Timer对象
        timer.start()  # 启动Timer对象
        while not Timer_Flag:
            time.sleep(0.01)
            lateral_value = line_follower.get_lateral_value() 
            lateral_value = max(min(lateral_value,0.55),-0.55)
            print(f"steering_value:{steering_value},lateral_value:{lateral_value}")
            Ctrl.pid_lateral_publish( -lateral_value)
        Timer_Flag = False   
    def Timer_task():
        global Timer_Flag
        Timer_Flag = True
    try:
        act(0)
        # #3.转到0度位置
        # # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,0,10,4):
        # #     continue
        # # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
        # # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,0,0.5,30):
        # #     continue
        # # exe(9,1000)
        line_follower.start_following()
        print(f"start following")
        while True:
            # continue
            exe_steering(1)
            exe_lateral(0)


            # if(line_follower.get_steering_value() > 0):
            #     print(f"右")
            #     Ctrl.update_and_publish(12)
            # else:
            #     print(f"左")
            #     Ctrl.update_and_publish(11)


            # print(f"get_steering_value:{line_follower.get_steering_value()}")
            # print(f"get_lateral_value:{line_follower.get_lateral_value()}")


    #     print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #     fix = 0
    #     fix_cos = math.cos(fix/180*math.pi)
    #     #2.前进0.9m，根据腿式里程计
    #     xyz = Lcm_Listener.xyz
    #     while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.8,0.50,1):
    #         continue
    #     while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.8,0.03,30):
    #         continue
    #     exe(9,1)
    #     #3.右转到270度位置
    #     print(f"移动完成：{Lcm_Listener.xyz[0] - xyz[0]}")
    #     while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,270,10,4):
    #         continue
    #     print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #     while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,270,0.5,30):
    #         continue
    #     print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #     exe(9,1)        
    #   # 开始扫描二维码
    #     qr_scanner.start_scanning()
    #     start_time = time.time()
    #     logger.debug("GetQRData: %s",qr_scanner.GetQRData())
    #     # 循环等待直到收到QR码数据或超时
    #     QR = 0
    #     while not QR:
    #         QR =  qr_scanner.GetQRData()
    #         print(f"QR:{QR}")
    #         exe(9,0.5)
    #         # if time.time() - start_time > timeout:
    #         #     logger.warning("等待QR码超时")
    #         #     break
    #     qr_scanner.stop_scanning()    
    #     print(f"QR:{QR}")
    #     if QR == "A-2":
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.7,0.50,1):
    #             continue  
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.7,0.01,30):
    #             continue
    #         exe(9,2)            
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,180,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,180,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.20,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.01,30):
    #             continue
    #         exe(9,2)        
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.3,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.01,30):
    #             continue
    #         act(10)
    #         act(0)
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,270,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,270,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.3,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.01,30):
    #             continue
    #         exe(9,2)        
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,0,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,0,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.30,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.01,30):
    #             continue
    #         exe(9,2)          
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.9,0.70,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.9,0.01,30):
    #             continue
    #         exe(9,2)
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,0,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,0,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)

        # exe(11,1.8)
        # exe(9,1.8)
        # exe(12,11)
        # exe(9,1.1)
        # exe(13,2)
        # exe(9,1.8)
        # exe(14,11.2)
        # exe(9,2)
        # exe(15,2.5)
        # exe(9,2)
        # exe(16,7.4)
        # exe(9,2)
        # exe(17,0.9)
        # exe(9,2)
        # exe(18,0.6)
        # exe(9,2)
        # exe(19,0.7)
        # exe(9,2)
            # fix = 0        
            # fix_cos = math.cos(fix/180*math.pi)
            # xyz = Lcm_Listener.xyz
            # while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.57,0.70,2):
            #     continue
            # while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.57,0.01,30):
            #     continue
            # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,27,10,2):
            #     continue
            # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
            # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,27,0.5,30):
            #     continue
            # print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
            # fix = Lcm_Listener.y
            # fix_cos = math.cos(fix/180*math.pi)
            # xyz = Lcm_Listener.xyz
            # while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.53,0.70,4):
            #     continue
            # while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.53,0.01,30):
            #     continue
            # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,60,10,4):
            #     continue
            # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
            # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,60,0.5,30):
            #     continue
            # print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
            # fix = Lcm_Listener.y
            # fix_cos = math.cos(fix/180*math.pi)
            # xyz = Lcm_Listener.xyz
            # while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.452,0.70,4):
            #     continue
            # while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.452,0.01,30):
            #     continue
            # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
            #     continue
            # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
            # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
            #     continue
            # print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt received, shutting down.")
        Ctrl.update_and_publish(10)
        while lcm_status.rec_msg.order_process_bar<97:
            Ctrl.update_and_publish(10)
    finally:
        # 确保停止黄线循迹
        line_follower.stop_following()
        # 清理资源
        lcm_status.quit()
        rclpy.shutdown()
        ros_thread.join()
        qr_scanner.destroy_node()
        line_follower.destroy_node()  # 销毁黄线循迹节点
        green_arrow_scanner.destroy_node()
        logger.debug("ROS nodes and executor successfully shut down.")
        sys.exit()

class Robot_Ctrl(object):
    def __init__(self):
        self.lc_s = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
        self.msg = robot_control_cmd_lcmt()
        current_dir = os.path.dirname(os.path.abspath(__file__))
        config_path = os.path.join(current_dir, "toml", "usergait.toml")
        self.steps = toml.load(config_path)
        self.life_count = 0
        self.consecutive = 0  # 连续满足条件的计数器
    def update_and_publish(self,num):
        self.msg.mode = self.steps["step"][num]["mode"]
        self.msg.gait_id = self.steps["step"][num]["gait_id"]
        self.msg.contact = self.steps["step"][num]["contact"]
        self.msg.value = self.steps["step"][num]["value"]
        self.msg.duration = self.steps["step"][num]["duration"]
        self.life_count+=1
        self.msg.life_count = self.life_count % 128
        for i in range(3):
            self.msg.vel_des[i] = self.steps["step"][num]["vel_des"][i]
            self.msg.rpy_des[i] = self.steps["step"][num]["rpy_des"][i]
            self.msg.pos_des[i] = self.steps["step"][num]["pos_des"][i]
            self.msg.acc_des[i] = self.steps["step"][num]["acc_des"][i]
            self.msg.acc_des[i + 3] = self.steps["step"][num]["acc_des"][i + 3]
            self.msg.foot_pose[i] = self.steps["step"][num]["foot_pose"][i]
            self.msg.ctrl_point[i] = self.steps["step"][num]["ctrl_point"][i]
        for i in range(2):
            self.msg.step_height[i] = self.steps["step"][num]['step_height'][i]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())
    def pid_steering_publish(self, steering_value):
        self.msg.mode = 11
        self.msg.gait_id = 10
        self.life_count += 1 
        self.msg.life_count = self.life_count % 128
        self.msg.duration = 0

        self.msg.rpy_des = [0 , -0.25, 0]
        self.msg.pos_des = [0, 0, 0.2]
        
        speed = abs(2.5 - abs(steering_value)) * 0.4

        steering_value = steering_value * 1.4
        print(f"speed:{speed}")
        self.msg.vel_des = [speed, 0, steering_value]
        self.msg.step_height = [0.01, 0.01]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())
    def pid_lateral_publish(self, lateral_value):
        self.msg.mode = 11
        self.msg.gait_id = 10
        self.life_count += 1 
        self.msg.life_count = self.life_count % 128
        self.msg.duration = 0

        self.msg.rpy_des = [0 , -0.25, 0]
        self.msg.pos_des = [0, 0, 0.2]
        
        # speed = abs(0.55 - abs(lateral_value)) * 0.4

        lateral_value = lateral_value * 0.5
        # print(f"speed:{speed}")
        self.msg.vel_des = [0, lateral_value, 0]
        self.msg.step_height = [0.01, 0.01]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())


    def move_to_target_position_fast(self, cur_error, tar_error,threshold,required_consecutive):
            """
            基于线性路程差的快速到位函数。

            :param cur_position: 当前位移（单位同 tar_position）
            :param tar_position: 目标位移
            :return: 当连续 required_consecutive 次测量都在阈值内时，返回 True，否则 False
            """

            # 计算路程差
            diff = tar_error - cur_error

            # 方向判定
            if abs(diff) < 1e-6:
                direction = "No movement needed"
            elif diff > 0:
                direction = "Forward"
            else:
                direction = "Backward"

            # 检查是否在阈值范围内
            if abs(diff) < threshold:
                self.consecutive += 1
                print(f"[OK] consecutive={self.consecutive}, error={diff:.4f}")
                # 稍作延时，避免读数抖动过快
                time.sleep(0.01)
            else:
                self.consecutive = 0

            # 发布运动命令
            if direction == "Forward":
                self.update_and_publish(5)
            elif direction == "Backward":
                self.update_and_publish(6)
            else:
                # 误差极小，不需要移动
                pass

            # 判断是否完成
            if self.consecutive >= required_consecutive:
                print("Target reached!")
                return True
            else:
                return False
    def move_to_target_position_slow(self, cur_error, tar_error,threshold,required_consecutive):
            """
            基于线性路程差的快速到位函数。

            :param cur_error: 当前位移（单位同 tar_error）
            :param tar_error: 目标位移
            :return: 当连续 required_consecutive 次测量都在阈值内时，返回 True，否则 False
            """

            # 计算路程差
            diff = tar_error - cur_error

            # 方向判定
            if abs(diff) < 1e-6:
                direction = "No movement needed"
            elif diff > 0:
                direction = "Forward"
            else:
                direction = "Backward"

            # 检查是否在阈值范围内
            if abs(diff) < threshold:
                self.consecutive += 1
                print(f"[OK] consecutive={self.consecutive}, error={diff:.4f}")
                # 稍作延时，避免读数抖动过快
                time.sleep(0.01)
            else:
                self.consecutive = 0

            # 发布运动命令
            if direction == "Forward":
                self.update_and_publish(1)
            elif direction == "Backward":
                self.update_and_publish(2)
            else:
                # 误差极小，不需要移动
                pass

            # 判断是否完成
            if self.consecutive >= required_consecutive:
                print("Target reached!")
                return True
            else:
                return False                        

    def move_to_target_angle_fast(self,cur_angle,tar_angle,threshold,required_consecutive):

        diff = (tar_angle - cur_angle + 360) % 360
        if diff == 0:
            direction = "No rotation needed"
        elif diff > 180:
            direction = "Clockwise"  # 顺时针旋转更短
        else:
            direction = "Counterclockwise"  # 逆时针旋转更短
        ang_diff = abs(tar_angle-cur_angle)
        if ang_diff < threshold:
            self.consecutive += 1
            print(f"{self.consecutive},{ang_diff}")
            time.sleep(0.01)
        else:
            self.consecutive = 0
        if direction == "Counterclockwise":
            self.update_and_publish(7)
        elif direction == "Clockwise":
            self.update_and_publish(8)
        if self.consecutive >= required_consecutive:
            return True
        else:
            return False    
    def move_to_target_angle_slow(self,cur_angle,tar_angle,threshold,required_consecutive):
        diff = (tar_angle - cur_angle + 360) % 360
        if diff == 0:
            direction = "No rotation needed"
        elif diff > 180:
            direction = "Clockwise"  # 顺时针旋转更短
        else:
            direction = "Counterclockwise"  # 逆时针旋转更短
        ang_diff = abs(tar_angle-cur_angle)
        if ang_diff < threshold:
            self.consecutive += 1
            print(f"{self.consecutive},{ang_diff}")
            time.sleep(0.01)
        else:
            self.consecutive = 0
        if direction == "Counterclockwise":
            self.update_and_publish(3)
        elif direction == "Clockwise":
            self.update_and_publish(4)
        if self.consecutive >= required_consecutive:
            return True
        else:
            return False
# Main function
if __name__ == '__main__':
    main()
