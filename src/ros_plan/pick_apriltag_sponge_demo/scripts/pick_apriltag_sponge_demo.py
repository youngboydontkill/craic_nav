#!/usr/bin/env python3
# -*- coding: UTF-8 -*-
"""
    检测 AprilTag 海绵块的位姿 pose，从当前手臂位置规划到 pose

    首先通过固定轨迹点去到待抓取的位置，接下来视觉感知识别实时抓取，视觉规划 epoch 2次
    （一次规划的试规划为3次，找到方差最小的轨迹进行发布），然后抓取，抓取完之后把手收回去
"""
import sys
import rospy
import moveit_commander
import os
import sys
import time
import numpy as np
from enum import Enum
from scipy.spatial.transform import Rotation

script_dir = os.path.dirname(os.path.abspath(__file__))
kuavo_sdk_dir = script_dir + "/../../moveit_interface_plan/scripts/"
sys.path.append(kuavo_sdk_dir)

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest
from  moveit_msgs.msg import RobotState

from apriltag_ros.msg import AprilTagDetectionArray
from apriltag_ros.msg import AprilTagDetection
from std_msgs.msg  import Header, ColorRGBA
from visualization_msgs.msg import Marker

from utils import angle_to_rad, rad_to_angle
from planner import Planner
from logger import Logger
from publisher import Publisher
from executor import Executor
from kuavoRobotSDK import kuavo
from joint_posestamped import JointPoseStamped
from arm_ik import ArmIk
from pydrake.all import StartMeshcat

# 左手固定运动轨迹点
Point_zero = angle_to_rad([0, 0, 0, 0, 0, 0, 0])
Point_1 = angle_to_rad([ 20, 50, 0,   0, 10,   0, 0])
Point_2 = angle_to_rad([ 30, 90, 0, -50, 90, -30, 0])
Point_3 = angle_to_rad([-15, 90, 0, -50, 45, -35, 0])
Point_4 = angle_to_rad([-50, 50, 0, -30,  0, -20, -20])
# Point_5 = angle_to_rad([-50,  0, 0, -30,  0, -20, -10])
# Point_5 = angle_to_rad([-22.6, 15.0, 1.5, -23.5, 17.0, -50.0, 2.5])
Point_5 = angle_to_rad( [-21.4, 10.0, 0.7, -24.7, 14.0, -53.2, -0.5])

rospy.init_node("apriltag_pick_sponge_demo_node", anonymous=True)
moveit_commander.roscpp_initialize(sys.argv)

planner = Planner()
logger = Logger()
publisher = Publisher()
executor = Executor()
joint_posestamped = JointPoseStamped()
joint_state = JointState()

# 机器人版本(True 半身版本 | False 全身版本)
ROBOT_IS_HALF = False
if ROBOT_IS_HALF:
    from dynamic_biped.msg import robotArmInfo
else:
    from dynamic_biped.msg import robotArmQVVD

# 初始化标志变量
IF_NEW_FLAG = True
# 是否为第一次规划
FIRST_TRAJECTORY_FLAG = True
# 失败计数器
Failed_count = 1          
# 初始化计数器
trajectory_counter = 1
# 最大轨迹次数 2 规划一次 / 3 规划2次 / 4 规划3次
MAX_TRAJECTORY_COUNT = 3
# Y轴偏移量
Y_TO_MOVEIT_OFFSET = -0.015
 # 启动测试
TEST_FLAG=True 
# 检测识别的 AprilTag ID
AprilTagID = 1
 
class PickSpongeDemo(object):
    class DexterousHandPose(Enum):
        Zero = 0
        Open = 1,
        Catch = 2

    def __init__(self):
        self._move_group_name = planner.get_move_group_name()
        self._joint_name = planner.get_joint_name()
        self._kuavo_robot = kuavo("4_1_kuavo")
        
        # ArmIK
        end_frames_name = ['torso', 'l_hand_end_virtual', 'r_hand_end_virtual']
        model_file_path = script_dir + "/../../../ros_robotModel/biped_s3/urdf/biped_s3_arm.urdf"
        meshcat = StartMeshcat()
        self._arm_ik = ArmIk(model_file_path, end_frames_name, meshcat)
        self._arm_ik.init_state(0.0, 0.0, [0] * 14)

        if self._move_group_name == "r_arm_group":
            self.ee_name = "r_hand_end_virtual"
        else:
            self.ee_name = "l_hand_end_virtual"
            
        if TEST_FLAG == True:
            self._visualization_marker_pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)   
    def control_hand(self, pose:DexterousHandPose):
        zero_pose = [0, 0, 0, 0, 0, 0]
        hand_pose = [0, 0, 0, 0, 0, 0]
        if pose == PickSpongeDemo.DexterousHandPose.Zero:
            hand_pose = [0, 0, 0, 0, 0, 0]      # Zero
        elif pose == PickSpongeDemo.DexterousHandPose.Open:
            hand_pose = [100, 0, 0, 0, 0, 0]    # Open  
        else:
            hand_pose = [65, 65, 90, 90, 90, 90]# Catch

        if self._move_group_name == "r_arm_group":  
            self._kuavo_robot.set_end_control(zero_pose, hand_pose)
        else:
            self._kuavo_robot.set_end_control(hand_pose, zero_pose)

    def computeIK(self, posestamp:PoseStamped):
        joint_state_list = list(joint_state.position)
        if self._move_group_name == "r_arm_group":
            arm_joint_state = [0.0]*7 + joint_state_list
            self._arm_ik.set_arm_joint_state(arm_joint_state)
            curr_q = self._arm_ik.curr_q()
            arm_q = self._arm_ik.computeArmIK(curr_q, None, posestamp)
            if arm_q is not None:
                return arm_q[-7:]
        else:
            arm_joint_state = joint_state_list + [0.0]*7
            self._arm_ik.set_arm_joint_state(arm_joint_state)
            curr_q = self._arm_ik.curr_q()
            arm_q = self._arm_ik.computeArmIK(curr_q, posestamp, None)
            if arm_q is not None:
                return arm_q[:7]
        return None
    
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
        # 末端归零
        self.control_hand(PickSpongeDemo.DexterousHandPose.Zero)
        
        # 开启手臂规划模式
        self._kuavo_robot.set_robot_arm_ctl_mode(True)
        print("================= 固定点 轨迹规划 =====================")
        print("======================== ready to point_1 ========================")
        planner.set_start_state(Point_zero)
        traj = planner.plan_to_target_joints(Point_1)
        logger.dump_traj(traj, file_name="ready_p1")
        executor.execute_traj(traj, wait=True)

        print("======================== ready to point_2 ========================")
        planner.set_start_state(Point_1)
        traj = planner.plan_to_target_joints(Point_2)
        logger.dump_traj(traj, file_name="ready_p2")
        executor.execute_traj(traj, wait=True)

        print("======================== ready to point_3 ========================")
        planner.set_start_state(Point_2)
        traj = planner.plan_to_target_joints(Point_3)
        logger.dump_traj(traj, file_name="ready_p3")
        executor.execute_traj(traj, wait=True)

        print("======================== ready to point_4 ========================")
        planner.set_start_state(Point_3)
        traj = planner.plan_to_target_joints(Point_4)
        logger.dump_traj(traj, file_name="ready_p4")
        executor.execute_traj(traj, wait=True)
        
        print("======================== ready to point_5 ========================")
        planner.set_start_state(Point_4)
        traj = planner.plan_to_target_joints(Point_5)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name="ready_p5")

        print("======================== ready to pick sponge =======================")

        # 等待固定轨迹发布完毕
        time.sleep(2)

    def back_to_ready(self):
        """
        抓取完成，按照固定轨迹回去
        """
        # 开启手臂规划模式
        print("======================== back to ready ========================")
        curr_joint_state=joint_state.position
        planner.set_start_state(curr_joint_state)
        traj = planner.plan_to_target_joints(Point_5)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name="backto_ready")

        time.sleep(1.50)

    def back_to_zero(self):
        self._kuavo_robot.set_robot_arm_ctl_mode(True)
        # 抓完回去
        print("======================== back to point_4 ========================")
        planner.set_start_state(Point_5)
        traj = planner.plan_to_target_joints(Point_4)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name="backto_p4")

        print("======================== back to point_3 ========================")
        planner.set_start_state(Point_4)
        traj = planner.plan_to_target_joints(Point_3)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name=".._p3")

        print("======================== back to point_2 ========================")
        planner.set_start_state(Point_3)
        traj = planner.plan_to_target_joints(Point_2)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name="back_p2")

        print("======================== back to point_1 ========================")
        planner.set_start_state(Point_2)
        traj = planner.plan_to_target_joints(Point_1)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name="backto_p1")

        print("======================== back to point_0 ========================")
        planner.set_start_state(Point_1)
        traj = planner.plan_to_target_joints(Point_zero)
        executor.execute_traj(traj, wait=True)
        logger.dump_traj(traj, file_name="backto_p0")
        
        # 等待执行完毕 
        time.sleep(5.50)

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
    def move_towards_target(self, target_pose_stamped: PoseStamped, axis: str):
        """Move the end effector towards the target pose along a specific axis."""
        posestamped = joint_posestamped.posestamped(self.ee_name)
        if posestamped is None:
            raise ValueError("End-effector pose is not available.")
        
        closed_axis = 0.05
        diff = getattr(target_pose_stamped.pose.position, axis) - getattr(posestamped.pose.position, axis)
        if abs(diff) < closed_axis:
            return
        
        step = 0.035 * (-1 if diff < 0 else 1)
        step_count = min(3, int(abs(diff) / abs(step)) + 1)
        target_axis = getattr(target_pose_stamped.pose.position, axis) - closed_axis * (-1 if diff < 0 else 1)
        float_range = np.linspace(getattr(posestamped.pose.position, axis), 
                                target_axis,
                                step_count)
        for value in float_range:
            setattr(posestamped.pose.position, axis, value)
            ik_joint_state = self.calculate_inverse_kinematics(posestamped)
            if ik_joint_state is not None:
                self.plan_to_target_pose(ik_joint_state)
                ee_posestamped = joint_posestamped.posestamped(self.ee_name)
                print("ee_posestamped: ", ee_posestamped)
                # print("current joint_state:\n", rad_to_angle(joint_state.position))
                # print("", joint_state.position)
            else:
                pass

    def close_to_target(self, target_pose_stamped: PoseStamped):
        self.move_towards_target(target_pose_stamped, 'z')
        self.move_towards_target(target_pose_stamped, 'y')
        self.move_towards_target(target_pose_stamped, 'x')
        
    def detection_callback(self, msg:AprilTagDetectionArray):
        """
        AprilTagDetectionArray:
        id: [2]
            size: [0.04]
            pose: 
            header: 
                seq: 183
                stamp: 
                secs: 1722596831
                nsecs: 116998672
                frame_id: "torso"
            pose: 
                pose: 
                position: 
                    x: 0.5977108687518586
                    y: 0.30289356735460526
                    z: 0.047286603804560845
                orientation: 
                    x: -0.01726684419236475
                    y: 0.030777435391906402
                    z: 0.9743550086375224
                    w: -0.22223162633010823
        """  
        global IF_NEW_FLAG, trajectory_counter
        global FIRST_TRAJECTORY_FLAG, Failed_count
        global joint_state
        global Y_TO_MOVEIT_OFFSET
        global planner, logger, publisher, executor 

        # 安全检查
        if not msg.detections:
            rospy.logwarn("No detections in message.")
            return
        
        # 初始化一个变量来存储检测到的目标
        target_detection = None

        # # 遍历所有检测结果，查找 ID 为 2 的目标
        for detection in msg.detections:
            print("Detected valid object with ID:", detection.id[0])
            if detection.id[0] == AprilTagID:
                rospy.loginfo("Detected valid object with ID: %d", detection.id[0])
                target_detection = detection
                break

        # 如果没有找到 ID 为 2 的目标，则返回
        if target_detection is None:
            return 

        # 当前关节状态
        if not joint_state.position:
            rospy.logwarn("now_joint_state is None")
            return

        # 提取目标检测信息
        target_detection_pose=target_detection.pose.pose.pose 
        # 转换为pose_stamped
        target_pose_stamped = PoseStamped()
        target_pose_stamped.header.frame_id = "torso"
        target_pose_stamped.pose.position.x = target_detection_pose.position.x
        target_pose_stamped.pose.position.y = (target_detection_pose.position.y + Y_TO_MOVEIT_OFFSET)
        target_pose_stamped.pose.position.z = target_detection_pose.position.z

        # Orientation 1
        rpy1 = [0, -1.5707963, 0.78539815/3.0]
        rpy1_quat = Rotation.from_euler('xyz', rpy1).as_quat()
        orientation1 = Quaternion(-0.0005388071066334781, -0.7904212674887817, 0.00032694187655405566, 0.6125633213777487)
        
        rpy2 = [0, -1.308997, 0] #  [0, -1.5707963, 0] 
        rpy2_quat = Rotation.from_euler('xyz', rpy2).as_quat()
        orientation2 = Quaternion(rpy2_quat[0], rpy2_quat[1], rpy2_quat[2], rpy2_quat[3])
        
        # closed to target 
        # self.close_to_target(target_pose_stamped)

        ik_ok = False
        orientation_list = [orientation2, orientation1]
        for orientation in orientation_list:
            target_pose_stamped.pose.orientation = orientation
            ik_joint_state = self.computeIK(target_pose_stamped)
            if ik_joint_state is None:
                rospy.logwarn("computeIK failed!")
                # try IK 2 : calculate_inverse_kinematics
                ik_joint_state = self.calculate_inverse_kinematics(target_pose_stamped)
                if ik_joint_state is None:
                    rospy.logwarn("calculate inverse kinematics failed!")
                    continue
            
            ee_pose_stamped = joint_posestamped.posestamped(self.ee_name)            
            print("=====================================================")
            print("target pose_stamped:\n", target_pose_stamped.pose)
            print("=====================================================")
            print("current joint_state:\n", rad_to_angle(joint_state.position))
            print("=====================================================")      
            print("ik joint_state:\n", rad_to_angle(ik_joint_state))
            print("=====================================================")
            print("ee pose_stamped:\n", ee_pose_stamped)
            print("=====================================================")
            ik_ok = True
            break

        if ik_ok == False:
            rospy.logwarn("无法规划到改位置抓取，请放置在合理的区域内！")
            return 
        
        # 规划执行
        flag = self.plan_to_target_pose(ik_joint_state)
        if flag:
            if not IF_NEW_FLAG:
                publisher.start_auto_publish()
                IF_NEW_FLAG = True
            trajectory_counter += 1  # 增加计数器
            Failed_count = 0         # 失败计数器清0

            print("=====================================================")
            print("target joint_state:\n", rad_to_angle(joint_state.position))
            print(joint_state.position)
            print("=====================================================")
            print("apriltag pose_stamped:\n", target_detection.pose.pose.pose)
            print("=====================================================")
            
            fk_posestamped = self.calculate_forward_kinematics(joint_state)
            if fk_posestamped is not None:
                print("fk posestamped:\n", fk_posestamped)
                print("=====================================================")

            posestamped = joint_posestamped.posestamped(self.ee_name)
            if posestamped is not None:
                print("end_effector pose_stamped:\n", posestamped.pose)
                quat = [posestamped.pose.orientation.x,
                posestamped.pose.orientation.y,
                posestamped.pose.orientation.z,
                posestamped.pose.orientation.w]
                # 调整四元数顺序为 [x, y, z, w] 并转换为欧拉角
                rpy = Rotation.from_quat(quat).as_euler('zyx', degrees=False)
                print("ee_endeffector rpy:", rpy)
                print("=====================================================")
        else:
            rospy.logerr("Failed to plan trajectory")
            Failed_count+=1
            if Failed_count < 2:
                publisher.stop_auto_publish()
                IF_NEW_FLAG = False

        # 计数器
        if trajectory_counter >= MAX_TRAJECTORY_COUNT:
            key = input("按下Enter键 开始抓取海绵块 -------------")
            # ------------------- 抓取服务 -------------------
            # 打开虎口
            self.control_hand(PickSpongeDemo.DexterousHandPose.Open)
            time.sleep(0.5)
            # 合并爪子
            self.control_hand(PickSpongeDemo.DexterousHandPose.Catch)
            time.sleep(1)

            # 回到初始位置
            self.back_to_ready()
            self.control_hand(PickSpongeDemo.DexterousHandPose.Zero)
            time.sleep(1)
            self.back_to_zero()

            # ------------------- 结束 -------------------------
            rospy.loginfo("Planned 3 successful trajectories, shutting down...")
            rospy.signal_shutdown("Trajectory count limit reached")
    def joint_callback(self, data):
        global joint_state
        joint_state.header = Header()
        joint_state.header.stamp = rospy.Time.now()
        joint_state.name = self._joint_name
        if self._move_group_name == "r_arm_group":
            joint_state.position = data.q[-7:] # 右手关节数据 rad
        else:
            joint_state.position = data.q[:7] # 左手关节数据 rad
    
    def fake_detection_apriltag(self):
        # right hand pick position range:
        # 0.30, -0.14, 0.10  
        #  |       |     |
        # 0.42, -0.04, 0.23

        # 0.40, -0.08, 0.15  Good!
 
        case1_position = Point(0.40, -0.12, 0.15)
        box_position = case1_position

        marker = Marker()
        marker.header.frame_id = "torso"
        marker.header.stamp = rospy.Time.now()
        marker.ns = "cube"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position = box_position
        marker.pose.orientation = Quaternion(0, 0, 0, 1)

        marker.scale.x = 0.052
        marker.scale.y = 0.052
        marker.scale.z = 0.052

        marker.color = ColorRGBA(1.0, 0.0, 0.0, 1.0)
        self._visualization_marker_pub.publish(marker)

        # fake april tag
        det  = AprilTagDetection()
        det.id.append(AprilTagID)
        det.size = 0.042
        det.pose.header.seq = 183
        det.pose.pose.pose.position = box_position
        det.pose.pose.pose.orientation.x = 0.0889 
        det.pose.pose.pose.orientation.y = -0.04944
        det.pose.pose.pose.orientation.z = -0.762769
        det.pose.pose.pose.orientation.w = 0.6386189
        msg=AprilTagDetectionArray()
        msg.detections.append(det)
        self.detection_callback(msg)

def l_to_r(point):
    point[1] = -point[1]
    point[2] = -point[2]
    point[4] = -point[4]
    point[6] = -point[6]
    return point

if __name__ == "__main__":
    # 等待服务启动，按下inter键即可开始AprilTag抓取规划
    key = input("按下Enter键 开始进行 AprilTag 抓取规划 -------------")
    
    # 初始化固定的位置， 右手时需要调整
    if planner.get_move_group_name() == "r_arm_group":
       Point_1 = l_to_r(Point_1)
       Point_2 = l_to_r(Point_2)
       Point_3 = l_to_r(Point_3)
       Point_4 = l_to_r(Point_4)
       Point_5 = l_to_r(Point_5)
       
    logger.make_traj_dir()
    publisher.start_auto_publish()

    demo_instance = PickSpongeDemo()
    # 准备抓取
    demo_instance.ready_catch()

    # 订阅
    if ROBOT_IS_HALF:
        joint_sub = rospy.Subscriber('/robot_arm_q_v_tau', robotArmInfo, demo_instance.joint_callback)
    else:
        joint_sub = rospy.Subscriber('/robot_arm_q_v_tau', robotArmQVVD, demo_instance.joint_callback)
    if TEST_FLAG == False:
        # 订阅 /robot_tag_info 话题
        apriltag_sub = rospy.Subscriber("/robot_tag_info", AprilTagDetectionArray, demo_instance.detection_callback)
        
    # 设置频率为 10 Hz
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if TEST_FLAG == True:
            demo_instance.fake_detection_apriltag()
        # 在循环中处理回调
        rate.sleep()

    # 结束自动发布
    publisher.stop_auto_publish()