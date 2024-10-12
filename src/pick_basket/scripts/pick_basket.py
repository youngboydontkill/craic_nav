#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import time
import rospy
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), ""))

from common.utils import rpy_to_orientation
from common.config import Config
from control_hand import ControlHand
from control_arm import ControlArm

import moveit_msgs.msg
from typing import Tuple
from geometry_msgs.msg import Pose, Point, Quaternion
from apriltag_ros.msg import AprilTagDetectionArray

class PickBasketService(object):
    def __init__(self):
        self._config = Config(os.path.join(os.path.dirname(os.path.abspath(__file__)), '../config/config.json'))
        model_file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), self._config.model_file_path)
        # print("model_file_path: ", model_file_path)
        self._hand_controller = ControlHand()
        self._arm_controller = ControlArm(model_file_path)
        
        """ Config Variables """
        # Unused
        self._tag_pose = None
        self._tag_pose = Pose()
        self._tag_pose.position = Point(0.431445, -0.079152, 0.218723)
        self._tag_pose.orientation = Quaternion(0, 0, 0, 1)
        self._has_apriltag = False
        self._putdown_position = Point(0.431445, -0.079152, 0.218723) # TODO: 根据实物测试，选择合适的篮子的放置点
    
        """ ROS """
        # 订阅 apriltag 信息 NOTE: 每次都抓取同样的位置，不需要根据 tag 位置抓取
        # self._sub_apriltag = rospy.Subscriber("/robot_tag_info", AprilTagDetectionArray, self._detection_callback)

    def _detection_callback(self, msg:AprilTagDetectionArray):
        """
            apriltag 检测回调函数
        """
        if not msg.detections:
            return
        
        target_detection = None

        for detection in msg.detections:
            # print("Detected valid object with ID:", detection.id[0])
            if detection.id[0] == self._config.tag_id:
                # rospy.loginfo("Detected object with ID: %d", detection.id[0])
                target_detection = detection
                target_detection.pose.pose.pose.position.x += self._config.xyz_offset[0]
                target_detection.pose.pose.pose.position.y += self._config.xyz_offset[1]
                target_detection.pose.pose.pose.position.z += self._config.xyz_offset[2]
                # 保存 apriltag 信息
                self._tag_pose = target_detection.pose.pose.pose
                self._has_apriltag = True
                break

        if target_detection is None:
            rospy.logwarn("未识别到 ID 为 %d 的 AprilTag 标签", self._config.tag_id)
            return
    def _calculate_pick_basket_arm_traj(self, tag_pose:Pose) \
        -> Tuple[bool, moveit_msgs.msg.RobotTrajectory, moveit_msgs.msg.RobotTrajectory]:
        
        result = [False, None, None]
        
        if tag_pose is None:
            return result
        
        # 固定轨迹: 准备就绪 
        ready_traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       '..', self._config.ready_traj_path)
        ready_traj = self._arm_controller.load_traj(ready_traj_path)

        # 抓取轨迹: 从 ready 到 pick 
        ready_q = self._arm_controller.last_joint_q_of_traj(ready_traj)
        pick_pose = Pose()
        pick_pose.position = tag_pose.position
        pick_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        pick_traj = self._arm_controller.get_target_traj_by_pose(q0=ready_q, target_pose=pick_pose)

        if pick_traj is None: # 逆解失败，返回None
            rospy.loginfo("calculate_arm_traj, ik pick pose failed!")
            return result
        
        # 抬手轨迹: 从 pick 到 handup 
        handup_pose = Pose()
        handup_pose.position = pick_pose.position
        handup_pose.position.z += 0.06              # 抬高（单位m）
        handup_pose.position.y -= 0.00
        handup_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        pick_q = self._arm_controller.last_joint_q_of_traj(pick_traj)
        handup_traj = self._arm_controller.get_target_traj_by_pose(q0=pick_q, target_pose=handup_pose,num_points=20)

        if handup_traj is None: # 逆解失败，返回None
            rospy.loginfo("calculate_arm_traj, ik handup pose failed!")
            return result

        # 抬手归位轨迹：从 handup 到 ready
        handup_q = self._arm_controller.last_joint_q_of_traj(handup_traj)
        back_ready_traj = self._arm_controller.get_target_traj_by_q(q0=handup_q, q_target=ready_q)

        # 固定轨迹：返回原点
        goback_traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                        '..', self._config.goback_traj_path)
        goback_traj = self._arm_controller.load_traj(goback_traj_path)

        # 合并轨迹
        traj1 = self._arm_controller.merge_traj(ready_traj, pick_traj)
        traj2 = self._arm_controller.merge_traj(handup_traj, back_ready_traj)
        # TODO:如果需要将手收回身体侧边，则再拼接上 goback 轨迹
        # traj2 = self._arm_controller.merge_traj(traj2, goback_traj)
        
        return [True, traj1, traj2]

    def pick_basket(self, pick_position:Point = Point(0.431445, -0.079152, 0.178723))->bool:
        """
            抓取桌上的篮子
            -----------    
            执行流程: 轨迹1（原点-->ready点）-->轨迹2（ready点-->抓取点）--抓取--> 
                      --> 轨迹3（抓取点-->抬手点）-->轨迹4（抬手点-->ready点）--> 轨迹5（ready点-->原点）
            合并后  : 轨迹1+轨迹2 ---> 抓取 ---> 轨迹3+轨迹4+轨迹5
        """

        pick_pose = Pose()
        pick_pose.position = pick_position
        pick_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        
        success, traj1, traj2 = self._calculate_pick_basket_arm_traj(pick_pose)
        if success is False:
            rospy.logwarn("pick basket fail, calculate_arm_traj failed!")
            return False

        # 设置手臂外部控制
        # self._arm_controller.change_arm_ctrl_mode(0)
        self._arm_controller.change_arm_ctrl_mode(2)
        time.sleep(2)
        # self._arm_controller.arm_reset()

        # 1. 执行轨迹1
        print("pick basket: execute traj1")
        exe_success, time_count1 = self._arm_controller.execute_traj(traj1)
        if exe_success == False:
            rospy.logwarn("pick basket fail, execute_traj traj1 failed!")
            return False
        time.sleep(time_count1 + 1.5)
        print("pick basket 执行抓取轨迹: wait for {}s".format(time_count1))

        # 2. 到达抓取点，并灵巧手抓取
        self._hand_controller.open(hand = ControlHand.Hand.Right)
        time.sleep(1.0)
        self._hand_controller.pick(hand = ControlHand.Hand.Right)
        time.sleep(1.0)
        
        # 3. 执行轨迹2
        exe_success, time_count2 = self._arm_controller.execute_traj(traj2)
        if exe_success == False:
            rospy.logwarn("pick basket fail, execute_traj traj2 failed!")
            return False        
        print("pick basket 执行抬手返回轨迹: wait for {}s".format(time_count2))
        time.sleep(time_count2 + 1.5)
        # self._hand_controller.release()

        return True
    
    def _calculate_pushdown_basket_arm_traj(self, pose:Pose) \
        -> Tuple[bool, moveit_msgs.msg.RobotTrajectory, moveit_msgs.msg.RobotTrajectory]:
        pass
        result = [False, None, None]

        # 固定轨迹: 准备就绪 
        ready_traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       '..', self._config.ready_traj_path)
        ready_traj = self._arm_controller.load_traj(ready_traj_path)
        ready_q = self._arm_controller.last_joint_q_of_traj(ready_traj)

        pushdown_traj = self._arm_controller.get_target_traj_by_pose(q0=ready_q, target_pose=pose,num_points=20)
        if pushdown_traj is None:
            rospy.loginfo("putdown_basket, ik pushdown pose failed!")
            return result
        
        # 抬手: 从 pushdown 到 handup 
        handup_pose = Pose()
        handup_pose.position = pose.position
        handup_pose.position.z += 0.06              # 抬高（单位m）
        handup_pose.position.y -= 0.00
        handup_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        pushdown_q = self._arm_controller.last_joint_q_of_traj(pushdown_traj)
        handup_traj = self._arm_controller.get_target_traj_by_pose(q0=pushdown_q, target_pose=handup_pose)
        if handup_traj is None:
            rospy.loginfo("putdown_basket, ik handup pose failed!")
            return result
        
        # 合并归位轨迹
        goback_traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                        '..', self._config.goback_traj_path)
        goback_traj = self._arm_controller.load_traj(goback_traj_path)
        backready_traj = self._arm_controller.get_target_traj_by_q(q0=pushdown_q, q_target=ready_q)
        traj1 = self._arm_controller.merge_traj(handup_traj, backready_traj)
        back_traj = self._arm_controller.merge_traj(traj1, goback_traj)
        
        # 返回放置轨迹和抬手归位轨迹
        return [True, pushdown_traj, back_traj]
    def putdown_basket(self, putdown_position:Point = Point(0.431445, -0.079152, 0.188723))->bool:
        """
            放置篮子到桌子上
            pushdown 然后松开然后手臂归位
        """
        pushdown_pose = Pose()
        pushdown_pose.position = putdown_position
        pushdown_pose.orientation = rpy_to_orientation(self._config.pick_pose)

        success, pushdown_traj, back_traj = self._calculate_pushdown_basket_arm_traj(pushdown_pose)
        if success is False:
            rospy.logwarn("putdown basket fail, calculate_arm_traj failed!")
            return False
        
        # 设置手臂外部控制
        # self._arm_controller.change_arm_ctrl_mode(0)
        self._arm_controller.change_arm_ctrl_mode(2)
        time.sleep(2)
        # 执行放置轨迹
        exe_success, time_count1 = self._arm_controller.execute_traj(pushdown_traj)
        if exe_success == False:
            rospy.logwarn("putdown basket fail, execute_traj traj1 failed!")
            return False
        print("putdown_basket 执行放置轨迹: wait for {}s".format(time_count1))
        time.sleep(time_count1)

        self._hand_controller.release() # 松开手
        time.sleep(1.0)

        # 执行归位轨迹
        exe_success, time_count2 = self._arm_controller.execute_traj(back_traj)
        if exe_success == False:
            rospy.logwarn("putdown basket fail, execute_traj traj2 failed!")
            return False
        print("putdown_basket 执行归位轨迹: wait for {}s".format(time_count2))
        time.sleep(time_count2)

        return True
    def arm_homing(self):
        """
            将手臂复位到初始位置
        """
        self._arm_controller.arm_reset()

    def set_arm_fixed(self):
        """
            固定手臂保持当前位置
        """
        # 手臂模式切换保持姿势
        self._arm_controller.change_arm_ctrl_mode(0) 

    def set_arm_flexible(self) -> bool:
        """
            手臂模式切换为灵活模式，行走时自动摆手
        """
        self._arm_controller.change_arm_ctrl_mode(1) 

if __name__ == "__main__":
    rospy.init_node("pick_basket_service_demo")
    pick_basket_service = PickBasketService()
    
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if pick_basket_service.pick_basket():
        # if pick_basket_service.putdown_basket():
            rospy.signal_shutdown("Pick basket finished!")
            break
        rate.sleep()
    rospy.logwarn("Exiting...")
    time.sleep(10)    