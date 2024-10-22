#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time
import rospy
import copy
from threading import Thread
from common.utils import rpy_to_orientation
from common.config import Config
from control_hand import ControlHand
from control_arm import ControlArm
from bezier_curve_planner import (
    load_action_frames_file, last_q_from_action_frames, 
    pushback_action_frames_rad, dump_action_data_to_tact_file,
    pushfront_action_frames_rad, get_timecost_from_action_frames
)
from typing import Tuple
from geometry_msgs.msg import Pose, Point, Quaternion

class PickBasketService(object):
    def __init__(self):
        self._config = Config(os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                           '../config/config.json'))
        model_file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                       self._config.model_file_path)
        
        self._hand_controller = ControlHand()
        self._arm_controller = ControlArm(model_file_path)
        
        """ Config Variables """
        self._handup_z_offset = 0.20  # 手抬高 handup_z_offset m

        self._holdon_pose = Pose(
            position=Point(x=0.411445, y=-0.259152, z=0.20872299999999996),
            orientation=Quaternion(x=-0.53, y=-0.49, z=0.468, w=0.506))
        
    def _calculate_pick_basket_arm_traj(self, ee_pose:Pose) \
        -> Tuple[bool, any, any]:
        
        result = [False, None, None]
        
        if ee_pose is None:
            return result

        # Get the ready pose
        action_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), self._config.ready_action_path)
        ready_action_frames = load_action_frames_file(action_path)

        # 抓取轨迹: 从 ready 到 pick 
        ready_q = last_q_from_action_frames(ready_action_frames)
        ready_q = ready_q[-7:]
        
        start_pose = Pose()
        start_pose.position = Point(0.40, -0.48, 1.11)
        start_pose.orientation = Quaternion(-0.3355, -0.76072, 0.15, 0.53)
        pick_pose = copy.deepcopy(ee_pose)
        success, pick_waypoints = self._arm_controller.get_interpolate_trajectory(ready_q, start_pose, pick_pose, 8.0, 5)
        if not success: # 逆解失败，返回None
            rospy.loginfo("calculate_pick_basket_arm_traj, get_interpolate_trajectory failed!")
            return result

        # 抬手轨迹: 从 pick 到 handup 
        pick_q = pick_waypoints[-1][1]
        handup_pose = copy.deepcopy(ee_pose)
        handup_pose.position.z += self._handup_z_offset # 抬高（单位m）
        success, handup_waypoints = self._arm_controller.get_interpolate_trajectory(pick_q, pick_pose, handup_pose, 3.5, 2)
        if not success: # 逆解失败，返回None
            rospy.loginfo("calculate_pick_basket_arm_traj, ik handup pose failed!")
            return result
        
        handup_q = handup_waypoints[-1][1]
        print("------------ calculate_pick_basket_arm_traj, handup_q: \n", handup_q)

        # 抬手到旁边
        side_pose = copy.deepcopy(handup_pose)
        side_pose.position.y -= 0.18 # 移动到旁边
        side_pose.position.z -= 0.10
        side_pose.orientation = Quaternion(-0.53, -0.49, 0.468, 0.506)
        print("------------ calculate_pick_basket_arm_traj, side_pose: \n", side_pose)

        side_q = self._arm_controller.IK(handup_q, side_pose)
        if side_q is None:
            rospy.loginfo("calculate_pick_basket_arm_traj, ik toside pose failed!")
            return result
        
        print("------------ calculate_pick_basket_arm_traj, side_q: \n", side_q)

        holdon_pose = copy.deepcopy(side_pose)
        holdon_pose.position.z -= 0.10
        holdon_q = self._arm_controller.IK(side_q, holdon_pose)
        if holdon_q is None: 
            rospy.loginfo("calculate_pick_basket_arm_traj, ik holdon_q pose failed!")
            return result
        
        print("------------ calculate_pick_basket_arm_traj, side_q: \n", side_q)

        # 抓取放旁边轨迹
        open_time_gap = get_timecost_from_action_frames(action_frames=ready_action_frames)
        for [time_gap, q] in pick_waypoints:
            pushback_action_frames_rad(action_frames=ready_action_frames, time_gap=time_gap, q_target_rad= [0.0]*7 + q)
        
        pick_time_gap = get_timecost_from_action_frames(action_frames=ready_action_frames)
        for [time_gap, q] in handup_waypoints:
            pushback_action_frames_rad(action_frames=ready_action_frames, time_gap=time_gap, q_target_rad= [0.0]*7 + q)

        pushback_action_frames_rad(action_frames=ready_action_frames, time_gap=3.5, q_target_rad= [0.0]*7 + side_q)
        pushback_action_frames_rad(action_frames=ready_action_frames, time_gap=2.5, q_target_rad= [0.0]*7 + holdon_q)

        print("open time gap:", open_time_gap)
        print("pick_time_gap:", pick_time_gap- open_time_gap)

        contrl_hand_cmd = [
            [open_time_gap, ControlHand.Hand.Right, 'open'],
            [pick_time_gap - open_time_gap, ControlHand.Hand.Right, 'pick'],
        ]

        return True, ready_action_frames, contrl_hand_cmd
    def pick_basket(self, pick_position:Point = Point(0.411445, -0.079152, 0.168723))->bool:
        """
            抓取桌上的篮子
            -----------    
        """

        pick_pose = Pose()
        pick_pose.position = pick_position
        pick_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        
        print("------------ pick basket, pick_pose: \n", pick_pose)
     
        success, action_frames, hand_cmds = self._calculate_pick_basket_arm_traj(pick_pose)
        if success is False:
            rospy.logwarn("pick basket fail, calculate_arm_traj failed!")
            return False

        # 设置手臂控制模式：切换为外部控制
        self._arm_controller.change_arm_ctrl_mode(2)
        time.sleep(2.0)

        dump_action_data_to_tact_file(action_frames, 'pick.tact')
        
        # 1. 执行轨迹1
        print("------------ pick basket: execute action frames")
        control_hand_thread = Thread(target=self.control_hand, args=(hand_cmds,))
        control_hand_thread.start()
        if self._arm_controller.execute_action_frames(action_frames) == False:
            rospy.logwarn("pick basket fail, execute_action_frames action_frames failed!")
            return False

        return True
    def _calculate_pushdown_basket_arm_traj(self, pose:Pose) \
        -> Tuple[bool, any, any]:
        pass
        result = [False, None, None]

        print("------------ calculate_pushdown_basket_arm_traj, pose: \n", pose)

        # Get the goback actions
        action_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), self._config.goback_action_path)
        back_action_frames = load_action_frames_file(action_path)

        # Get ready q 
        action_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), self._config.ready_action_path)
        ready_action_frames = load_action_frames_file(action_path)
        ready_q = last_q_from_action_frames(ready_action_frames)
        ready_q = ready_q[-7:]

        # Holdon
        holdon_q = self._arm_controller.IK(ready_q, self._holdon_pose)
        if holdon_q is None:
            rospy.loginfo("calculate_pushdown_basket_arm_traj, ik holdon_q pose failed!")
            return result
        
        pushdown_q = self._arm_controller.IK(holdon_q, pose)
        if pushdown_q is None:
            rospy.loginfo("calculate_pushdown_basket_arm_traj, ik pushdown pose failed!")
            return result
        
        print("------------ calculate_pushdown_basket_arm_traj, pushdown_q: \n", pushdown_q)

        # handup 
        handup_pose = copy.deepcopy(pose)
        handup_pose.position.z += self._handup_z_offset - 0.02 # 抬高（单位m）
        handup_pose.orientation = rpy_to_orientation(self._config.handup_pose)
        print("------------ calculate_pushdown_basket_arm_traj, handup_pose: \n", handup_pose)

        handup_q = self._arm_controller.IK(pushdown_q, handup_pose)
        if handup_q is None:
            rospy.loginfo("calculate_pushdown_basket_arm_traj, ik handup pose failed!")
            return result
        
        print("------------ calculate_pushdown_basket_arm_traj, handup_q: \n", handup_q)

        contrl_hand_cmd = [
            [6.5, ControlHand.Hand.Right, 'release']
        ]

        # holdon --> handup --> pushdown --> handup --> goback
        pushfront_action_frames_rad(action_frames=back_action_frames, time_gap=2.5, q_target_rad= [0.0]*7 + handup_q)
        pushfront_action_frames_rad(action_frames=back_action_frames, time_gap=2.5, q_target_rad= [0.0]*7 + pushdown_q)
        pushfront_action_frames_rad(action_frames=back_action_frames, time_gap=2.5, q_target_rad= [0.0]*7 + handup_q)
        pushfront_action_frames_rad(action_frames=back_action_frames, time_gap=2.5, q_target_rad= [0.0]*7 + holdon_q)
        pushfront_action_frames_rad(action_frames=back_action_frames, time_gap=2.5, q_target_rad= [0.0]*7 + holdon_q)

        # 返回放置轨迹和抬手归位轨迹
        return [True, back_action_frames, contrl_hand_cmd]
    
    def putdown_basket(self, putdown_position:Point = Point(0.431445, -0.079152, 0.188723))->bool:
        """
            放置篮子到桌子上
            pushdown 然后松开然后手臂归位
        """
        pushdown_pose = Pose() 
        pushdown_pose.position = copy.deepcopy(putdown_position)
        pushdown_pose.orientation = rpy_to_orientation(self._config.pick_pose)

        success, action_frames, hand_contrl = self._calculate_pushdown_basket_arm_traj(pushdown_pose)
        if success is False:
            rospy.logwarn("putdown basket fail, calculate_arm_traj failed!")
            return False
        
        # 设置手臂外部控制
        self._arm_controller.change_arm_ctrl_mode(2)
        time.sleep(2)

        dump_action_data_to_tact_file(action_frames, 'put.tact')
        
        # 1. 执行轨迹1
        print("------------ putdown basket: execute action frames")
        if self._arm_controller.execute_action_frames(action_frames) == False:
            rospy.logwarn("pick basket fail, execute_action_frames action_frames failed!")
            return False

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

    def control_hand(self, cmds:list):
        time.sleep(2.5)
        for [time_gap, hand, action] in cmds:
            time.sleep(time_gap)
            self._hand_controller.control(hand, action)

if __name__ == "__main__":
    rospy.init_node("pick_basket_service_demo")
    pick_basket_service = PickBasketService()
    
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if pick_basket_service.pick_basket(pick_position = Point(0.411445, -0.079152, 0.208723)):
            time.sleep(1.5)
            # 放置回去
            # pick_basket_service.putdown_basket(putdown_position = Point(0.431445, -0.079152, 0.20723)) 
            rate.sleep()
            rospy.signal_shutdown("Pick basket finished!")
            break
        rate.sleep()
    rospy.logwarn("Exiting...")
    time.sleep(3)    