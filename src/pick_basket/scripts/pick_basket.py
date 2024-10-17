#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import time
import rospy
import copy
import math
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), ""))

from common.utils import rpy_to_orientation
from common.config import Config
from control_hand import ControlHand
from control_arm import ControlArm

import moveit_msgs.msg
from typing import Tuple
from geometry_msgs.msg import Pose, Point, Quaternion

fixed_traj_positions = [
        [math.radians(angle) for angle in [0,0,0,0,0,0,0]],
        [math.radians(angle) for angle in [-3,-10,-15,-15,20,-10,10]],
        [math.radians(angle) for angle in [-6,-20,-25,-25,26,-14,16]],
        [math.radians(angle) for angle in [-11,-40,-24,-25,26,-14,16]],
        [math.radians(angle) for angle in [-35,-40,-12,-30,4,-14,16]],
        [math.radians(angle) for angle in [-35,-20,-5,-55,50,-30,10]]
]

fixed_traj_times = [2, 4, 5.5, 9, 13, 16]

class PickBasketService(object):
    def __init__(self):
        self._config = Config(os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                           '../config/config.json'))
        model_file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                       self._config.model_file_path)
        
        self._hand_controller = ControlHand()
        self._arm_controller = ControlArm(model_file_path)
        
        """ Config Variables """
        self._handup_z_offset = 0.13  # 手抬高 handup_z_offset m
        self._ready_pose = Pose()

        self._ready_pose.position = Point(0.40283254624009835,-0.3052970590934898, 0.20502325827796238)
        self._ready_pose.orientation = Quaternion(-0.3277447211016064, -0.6675616824694373, 0.4495501530037256,0.49482265289993677)
    def _calculate_pick_basket_arm_traj(self, ee_pose:Pose) \
        -> Tuple[bool, list, list]:
        
        result = [False, None, None]
        
        if ee_pose is None:
            return result

        # 抓取轨迹: 从 ready 到 pick 
        ready_q = fixed_traj_positions[-1]
        pick_pose = copy.deepcopy(ee_pose)
        pick_q = self._arm_controller.IK(ready_q, pick_pose)
        
        if pick_pose is None: # 逆解失败，返回None
            rospy.loginfo("calculate_pick_basket_arm_traj, ik pick pose failed!")
            return result
        
        # 抬手轨迹: 从 pick 到 handup 
        handup_pose = copy.deepcopy(ee_pose)
        handup_pose.position.z += self._handup_z_offset # 抬高（单位m）
        handup_q = self._arm_controller.IK(pick_q, handup_pose)
        if handup_q is None: # 逆解失败，返回None
            rospy.loginfo("calculate_pick_basket_arm_traj, ik handup pose failed!")
            return result

        # 抬手到旁边
        side_pose = copy.deepcopy(handup_pose)
        side_pose.position.y -= 0.15 # 移动到旁边
        print("------------ calculate_pick_basket_arm_traj, side_pose: \n", side_pose)

        side_q = self._arm_controller.IK(handup_q, side_pose)
        if side_q is None: # 逆解失败，返回None
            rospy.loginfo("calculate_pick_basket_arm_traj, ik toside pose failed!")
            return result
        
        # 抬手归位轨迹：从 toside 到 ready
        traj1 = []
        for i in range(len(fixed_traj_times)-1):  # 固定轨迹: 准备就绪 
            traj1.append([fixed_traj_positions[i], fixed_traj_times[i]])
        traj1.append([pick_q, fixed_traj_times[-1] + 4]) # 抓取轨迹
        
        traj2 = []
        traj2.append([pick_q, 1])
        traj2.append([handup_q, 5])
        traj2.append([side_q, 8])
        traj2.append([ready_q, 10])

        return True, traj1, traj2
    def pick_basket(self, pick_position:Point = Point(0.411445, -0.079152, 0.168723))->bool:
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
        
        print("------------ pick basket, pick_pose: \n", pick_pose)
     
        success, traj1, traj2 = self._calculate_pick_basket_arm_traj(pick_pose)
        if success is False:
            rospy.logwarn("pick basket fail, calculate_arm_traj failed!")
            return False

        # 设置手臂控制模式：切换为外部控制
        # self._arm_controller.change_arm_ctrl_mode(0)
        self._arm_controller.change_arm_ctrl_mode(2)
        time.sleep(2.0)

        # 1. 执行轨迹1
        print("------------ pick basket: execute traj1")
        exe_success, time_count1 = self._arm_controller.execute_joint_frames(traj1, start_time_point=1.5)
        if exe_success == False:
            rospy.logwarn("pick basket fail, execute_traj traj1 failed!")
            return False
        print("------------ pick basket 执行抓取轨迹: wait for {}s".format(time_count1))
        time.sleep(time_count1+4)

        # 2. 到达抓取点，并灵巧手抓取
        self._hand_controller.open(hand = ControlHand.Hand.Right)
        time.sleep(0.2)
        self._hand_controller.pick(hand = ControlHand.Hand.Right)
        time.sleep(0.2)
        
        # 3. 执行轨迹2
        exe_success, time_count2 = self._arm_controller.execute_joint_frames(traj2, start_time_point=0.5)
        if exe_success == False:
            rospy.logwarn("pick basket fail, execute_traj traj2 failed!")
            return False        
        print("------------ pick basket 执行抬手返回轨迹: wait for {}s".format(time_count2))
        time.sleep(time_count2+4)
        # self._hand_controller.release() # Debug only

        return True
    
    def _calculate_pushdown_basket_arm_traj(self, pose:Pose) \
        -> Tuple[bool, moveit_msgs.msg.RobotTrajectory, moveit_msgs.msg.RobotTrajectory]:
        pass
        result = [False, None, None]

        print("------------ calculate_pushdown_basket_arm_traj, pose: \n", pose)

        holdon_q = fixed_traj_positions[-1] #保持的姿态
        pushdown_q = self._arm_controller.IK(holdon_q, pose)
        if pushdown_q is None:
            rospy.loginfo("calculate_pushdown_basket_arm_traj, ik pushdown pose failed!")
            return result
        
        # 抬手: 从 pushdown 到 handup 
        handup_pose = copy.deepcopy(pose)
        handup_pose.position.z += self._handup_z_offset - 0.02 # 抬高（单位m）
        handup_pose.orientation = rpy_to_orientation(self._config.handup_pose)
        print("------------ calculate_pushdown_basket_arm_traj, handup_pose: \n", handup_pose)

        handup_q = self._arm_controller.IK(pushdown_q, handup_pose)
        if handup_q is None:
            rospy.loginfo("calculate_pushdown_basket_arm_traj, ik handup pose failed!")
            return result

        traj1 = []
        traj2 = []
        
        traj1.append([holdon_q, 2])
        traj1.append([handup_q, 6.5])
        traj1.append([pushdown_q, 9.5])

        traj2.append([pushdown_q, 2])
        traj2.append([handup_q, 6.5])
        traj2.append([holdon_q, 11])
        for i in range(len(fixed_traj_times) - 2, -1, -1): # 固定轨迹: 归位
            traj2.append([fixed_traj_positions[i], traj2[-1][1]+3.5])
    
        # 返回放置轨迹和抬手归位轨迹
        return [True, traj1, traj2]
    def putdown_basket(self, putdown_position:Point = Point(0.431445, -0.079152, 0.188723))->bool:
        """
            放置篮子到桌子上
            pushdown 然后松开然后手臂归位
        """
        pushdown_pose = Pose() 
        pushdown_pose.position = copy.deepcopy(putdown_position)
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
        # TODO:如果物品没有在ready点，则不执行 traj1
        exe_success, time_count1 = self._arm_controller.execute_joint_frames(pushdown_traj, start_time_point=0.5)
        if exe_success == False:
            rospy.logwarn("putdown basket fail, execute_traj traj1 failed!")
            return False
        print("putdown_basket 执行放置轨迹: wait for {}s".format(time_count1))
        time.sleep(time_count1+4)

        self._hand_controller.release() # 松开手
        time.sleep(0.2)

        # 执行归位轨迹
        exe_success, time_count2 = self._arm_controller.execute_joint_frames(back_traj, start_time_point=0.5)
        if exe_success == False:
            rospy.logwarn("putdown basket fail, execute_traj traj2 failed!")
            return False
        print("putdown_basket 执行归位轨迹: wait for {}s".format(time_count2))
        time.sleep(time_count2+4)

        return True
    
    def is_graspable_position(self, q:Point):
        """
            是否可以抓取到该位置的篮子
            q ：末端执行器的位置
        """
        ee_pose = Pose()
        ee_pose.position.x = q.x
        ee_pose.position.y = q.y
        ee_pose.position.z = q.z
        ee_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        # print("ee_pose: ", ee_pose)
        success, _, _ = self._calculate_pick_basket_arm_traj(ee_pose=ee_pose)
        return success

    def is_putdown_position(self, q:Point):
        """
            是否可以放置篮子到该位置
            q ：末端执行器的位置
        """
        ee_pose = Pose()
        ee_pose.position.x = q.x
        ee_pose.position.y = q.y
        ee_pose.position.z = q.z
        ee_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        success, _, _ = self._calculate_pushdown_basket_arm_traj(pose=ee_pose)
        return success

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
        if pick_basket_service.pick_basket(pick_position = Point(0.411445, -0.079152, 0.168723)):
            time.sleep(1.5)
            # 放置回去
            pick_basket_service.putdown_basket(Point(0.411445, -0.079152, 0.188723))
            rospy.signal_shutdown("Pick basket finished!")
            break
        rate.sleep()
    rospy.logwarn("Exiting...")
    time.sleep(10)    