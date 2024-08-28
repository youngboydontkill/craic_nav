#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import sys
import rospy
import moveit_commander
import os
import sys
import time
from enum import Enum
from scipy.spatial.transform import Rotation

script_dir = os.path.dirname(os.path.abspath(__file__))
kuavo_sdk_dir = script_dir + "/../../moveit_interface_plan/scripts/"
sys.path.append(kuavo_sdk_dir)

from geometry_msgs.msg import PoseStamped, Quaternion
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState
from std_msgs.msg  import Header

from utils import angle_to_rad
from planner import Planner
from logger import Logger
from publisher import Publisher
from executor import Executor
from kuavoRobotSDK import kuavo
from joint_posestamped import JointPoseStamped
from apriltag_ros.msg import AprilTagDetectionArray
from apriltag_ros.msg import AprilTagDetection

# 检测识别的 AprilTag ID
AprilTagID = 1

# 左手固定运动轨迹点
Point_zero = angle_to_rad([0, 0, 0, 0, 0, 0, 0])
Point_1 = angle_to_rad([ 20, 50, 0,   0, 10,   0, 0])
Point_2 = angle_to_rad([ 30, 90, 0, -50, 90, -30, 0])
Point_3 = angle_to_rad([-15, 90, 0, -50, 45, -35, 0])
Point_4 = angle_to_rad([-50, 50, 0, -30,  0, -20, -20])
Point_ready = angle_to_rad( [-21.4, 10.0, 0.7, -24.7, 14.0, -53.2, -0.5])
ready_points = [Point_zero, Point_1, Point_2, Point_3, Point_4, Point_ready]

rospy.init_node("apriltag_pick_sponge_cali_node", anonymous=True, log_level=rospy.WARN)
moveit_commander.roscpp_initialize(sys.argv)

planner = Planner()
logger = Logger()
publisher = Publisher()
executor = Executor()
joint_posestamped = JointPoseStamped()
joint_state = JointState()
april_tag = AprilTagDetection()

# 机器人版本(True 半身版本 | False 全身版本)
ROBOT_IS_HALF = False
if ROBOT_IS_HALF:
    from dynamic_biped.msg import robotArmInfo
else:
    from dynamic_biped.msg import robotArmQVVD

class PickSpongeDemo(object):
    class DexterousHandPose(Enum):
        Zero = 0
        Open = 1,
        Catch = 2

    def __init__(self):
        self._move_group_name = planner.get_move_group_name()
        self._joint_name = planner.get_joint_name()
        self._kuavo_robot = kuavo("4_1_kuavo")
        
        if self._move_group_name == "r_arm_group":
            self.ee_name = "r_hand_end_virtual"
        else:
            self.ee_name = "l_hand_end_virtual"

        self.key_to_axis = {
            # position
            'q': ('position', 'x', +0.02),
            'w': ('position', 'x', -0.02),
            'a': ('position', 'y', +0.02),
            's': ('position', 'y', -0.02),
            'z': ('position', 'z', +0.02),
            'x': ('position', 'z', -0.02),
            # rpy radian
            'e': ('rpy', 'x', +0.0873),
            'r': ('rpy', 'x', -0.0873),
            'd': ('rpy', 'y', +0.0873),
            'f': ('rpy', 'y', -0.0873),
            'c': ('rpy', 'z', +0.0873),
            'v': ('rpy', 'z', -0.0873),
        }    
    def control_hand(self, pose:DexterousHandPose):
        hand_pose = [0, 0, 0, 0, 0, 0]
        if pose == PickSpongeDemo.DexterousHandPose.Zero:
            hand_pose = [0, 0, 0, 0, 0, 0]    # Zero
        elif pose == PickSpongeDemo.DexterousHandPose.Open:
            hand_pose = [0, 0, 0, 0, 0, 0]    # Open
        else:
            hand_pose = [0, 50, 50, 50, 50, 50]# Catch

        self._kuavo_robot.set_end_control(hand_pose, hand_pose)
    
    def calculate_forward_kinematics(self, joint_state):
        fk_service = rospy.ServiceProxy('/compute_fk', GetPositionFK)
        fk_request = GetPositionFKRequest()
        fk_request.header.frame_id = 'torso'    
        fk_request.fk_link_names = [self.ee_name]
        fk_request.robot_state = RobotState()
        fk_request.robot_state.joint_state = joint_state
        try:
            fk_response = fk_service(fk_request)
            if fk_response.error_code.val == fk_response.error_code.SUCCESS:
                return fk_response.pose_stamped[0]
            else:
                rospy.logerr("Forward kinematics failed with error code: %d", fk_response.error_code.val)
                return None
        except rospy.ServiceException as e:
            rospy.logerr("Service call failed: %s", str(e))
            return None
    def calculate_inverse_kinematics(self, target_pose_stamped):
        ik_service = rospy.ServiceProxy('/compute_ik', GetPositionIK)
        ik_request = GetPositionIKRequest()
        
        ik_request.ik_request.group_name = planner.get_move_group_name()  # 设置运动规划组名称
        ik_request.ik_request.robot_state.joint_state.name = self._joint_name
        ik_request.ik_request.robot_state.joint_state.position = joint_state.position
        ik_request.ik_request.pose_stamped = target_pose_stamped  # 设置目标末端位姿
        ik_request.ik_request.timeout = rospy.Duration(0.2)  # 设置逆解计算时间限制

        try:
            ik_response = ik_service(ik_request)
            if ik_response.error_code.val == ik_response.error_code.SUCCESS:
                left_arm_angles_rad   = ik_response.solution.joint_state.position[0:7]    # 左手的关节角度
                right_arm_angles_rad  = ik_response.solution.joint_state.position[15:22]  # 右手的关节角度
                if planner.get_move_group_name() == "r_arm_group":
                    return right_arm_angles_rad
                else:
                    return left_arm_angles_rad
            else:
                # rospy.logerr("Inverse kinematics failed with error code: %d", ik_response.error_code.val)
                return None
        except rospy.ServiceException as e:
            rospy.logerr("Service call failed: %s", str(e))
            return None
    def ready_catch(self):        
        self._kuavo_robot.set_robot_arm_ctl_mode(True)
        for index in range(len(ready_points)-1):
            planner.set_start_state(ready_points[index])
            traj = planner.plan_to_target_joints(ready_points[index+1])
            executor.execute_traj(traj, wait=True)
        time.sleep(3)

    def back_to_ready(self):
        curr_joint_state=joint_state.position
        planner.set_start_state(curr_joint_state)
        traj = planner.plan_to_target_joints(Point_ready)
        executor.execute_traj(traj, wait=True)
        time.sleep(1.50)

    def back_to_zero(self):
        points = [Point_ready, Point_4, Point_3, Point_2, Point_1, Point_zero]
        self._kuavo_robot.set_robot_arm_ctl_mode(True)
        for index in range(len(points)-1):
            planner.set_start_state(points[index])
            traj = planner.plan_to_target_joints(points[index+1])
            executor.execute_traj(traj, wait=True)
        time.sleep(3.5)

    def plan_to_target_pose(self, target_joint_state) -> bool:
        planner.set_start_state(joint_state.position)
        traj = planner.plan_to_target_joints(target_joint_state) 
        if traj:
            logger.dump_traj(traj, file_name="plan")
            executor.execute_traj(traj, wait=True)
            # 加入等待
            time.sleep(1.25)
            return True
        
        return False
    def adjust_posestamp(self, pose_stamped:PoseStamped):      
        ik_joint_state = self.calculate_inverse_kinematics(pose_stamped)
        if ik_joint_state is None:
            rospy.logerr("calculate inverse kinematics failed!")
            return 

        self.plan_to_target_pose(ik_joint_state)
        posestamped = joint_posestamped.posestamped(self.ee_name)
        if posestamped is not None:
            print(f"adjust current pose_stamped:\n {posestamped.pose}")
            
    def joint_callback(self, data):
        global joint_state
        joint_state.header = Header()
        joint_state.header.stamp = rospy.Time.now()
        joint_state.name = self._joint_name
        if self._move_group_name == "r_arm_group":
            joint_state.position = data.q[-7:] # 右手关节数据 rad
        else:
            joint_state.position = data.q[:7] # 左手关节数据 rad
    def detection_callback(self, msg:AprilTagDetectionArray):
        global april_tag
        if not msg.detections:
            return
        
        target_detection = None

        for detection in msg.detections:
            if detection.id[0] == AprilTagID:
                target_detection = detection
                break

        if target_detection is None:
            return
        
        april_tag = target_detection
    
    def wait_keypress(self):
        press_key = None
        print("\033[93m -------------------------------------------\n"
                  "position: x:[+:按键q,-:按键w], y:[+:按键a,-:按键s], z:[+:按键z,-:按键x]\n"
                  "rpy     : x:[+:按键e,-:按键r], y:[+:按键d,-:按键f], z:[+:按键c,-:按键v]\n"
                  "exit    : 按键 b \n"
                  "---------------------------------------------\033[0m")
        while not rospy.is_shutdown():
            press_key = input("\033[93mPress a key to move the end effector:\033[0m")
            if press_key in self.key_to_axis:
                return press_key
            elif press_key == 'b':
                return 'b'
    def adjust(self):
        global joint_posestamped
        while not rospy.is_shutdown():
            posestamped = joint_posestamped.posestamped(self.ee_name)
            if posestamped is None:
                continue
            
            key = self.wait_keypress()
            if key == 'b':
                break
            print(f'Moving end effector posestamped:\n {posestamped}')
            type, axis, delta = self.key_to_axis[key]
            if type == 'position':
                setattr(posestamped.pose.position, axis, getattr(posestamped.pose.position, axis) + delta)
            elif type == 'rpy':
                rpy = Rotation.from_quat([posestamped.pose.orientation.x, posestamped.pose.orientation.y, posestamped.pose.orientation.z, posestamped.pose.orientation.w]).as_euler('xyz')
                print(f"befor rpy:{rpy}")
                if key in ['e', 'r']:
                    rpy[0] += delta
                elif key in ['d', 'f']:
                    rpy[1] += delta
                elif key in ['c', 'v']:
                    rpy[2] += delta          
                quat = Rotation.from_euler('xyz', rpy).as_quat()
                posestamped.pose.orientation = Quaternion(quat[0], quat[1], quat[2], quat[3])
                print(f"after rpy:{rpy}")
            
            # adjust
            self.adjust_posestamp(posestamped)
def l_to_r(point):
    point[1] = -point[1]
    point[2] = -point[2]
    point[4] = -point[4]
    point[6] = -point[6]
    return point

def main():
    global Point_1, Point_2, Point_3, Point_4, Point_ready, cali_points
    _ = input("按下Enter键 开始进行校准 -------------")
    
    # 初始化固定的位置， 右手时需要调整
    if planner.get_move_group_name() == "r_arm_group":
       Point_1 = l_to_r(Point_1)
       Point_2 = l_to_r(Point_2)
       Point_3 = l_to_r(Point_3)
       Point_4 = l_to_r(Point_4)
       Point_ready = l_to_r(Point_ready)
       
    logger.make_traj_dir()
    publisher.start_auto_publish()

    demo_instance = PickSpongeDemo()
    
    # 订阅
    if ROBOT_IS_HALF:
        joint_sub = rospy.Subscriber('/robot_arm_q_v_tau', robotArmInfo, demo_instance.joint_callback)
    else:
        joint_sub = rospy.Subscriber('/robot_arm_q_v_tau', robotArmQVVD, demo_instance.joint_callback)
    
    apriltag_sub = rospy.Subscriber("/robot_tag_info", AprilTagDetectionArray, demo_instance.detection_callback)

    rospy.logwarn(f"校准模式：请使用使用 apriltag Id 为{AprilTagID}的海绵块进行校准")
    
    # 准备抓取
    demo_instance.ready_catch()
    demo_instance.control_hand(PickSpongeDemo.DexterousHandPose.Zero)
    
    demo_instance.adjust()
    
    demo_instance.back_to_ready()
    demo_instance.back_to_zero()
    demo_instance.control_hand(PickSpongeDemo.DexterousHandPose.Zero)
    
    publisher.stop_auto_publish()

if __name__ == "__main__":
    try:
       main()
    except KeyboardInterrupt:
        sys.exit(0)   