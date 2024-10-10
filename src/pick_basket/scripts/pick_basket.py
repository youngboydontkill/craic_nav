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
from geometry_msgs.msg import Pose
from apriltag_ros.msg import AprilTagDetectionArray

class PickBasketService(object):
    def __init__(self):
        self._config = Config(os.path.join(os.path.dirname(os.path.abspath(__file__)), '../config/config.json'))
        model_file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), self._config.model_file_path)
        # print("model_file_path: ", model_file_path)
        self._hand_controller = ControlHand()
        self._arm_controller = ControlArm(model_file_path)
        
        """ Config Variables """
        self._tag_pose = None
        self._has_apriltag = False

        """ ROS """
        # 订阅 apriltag 信息
        self._sub_apriltag = rospy.Subscriber("/robot_tag_info", AprilTagDetectionArray, self._detection_callback)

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
    def _calculate_pick_basket_arm_traj(self) \
        -> Tuple[moveit_msgs.msg.RobotTrajectory, moveit_msgs.msg.RobotTrajectory]:
        
        # 未识别到 apriltag
        if not self._has_apriltag:
            rospy.loginfo("calculate_arm_traj, no detection apriltag.")
            return None, None
        
        # 固定轨迹: 准备就绪 
        ready_traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       '..', self._config.ready_traj_path)
        ready_traj = self._arm_controller.load_traj(ready_traj_path)

        # 抓取轨迹: 从 ready 到 pick 
        ready_q = self._arm_controller.last_joint_q_of_traj(ready_traj)
        pick_pose = Pose()
        pick_pose.position = self._tag_pose.position
        pick_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        pick_traj = self._arm_controller.get_target_traj_by_pose(q0=ready_q, target_pose=pick_pose)

        if pick_traj is None: # 逆解失败，返回None
            rospy.loginfo("calculate_arm_traj, ik pick pose failed!")
            return None, None
        
        # 抬手轨迹: 从 pick 到 handup 
        handup_pose = Pose()
        handup_pose.position = pick_pose.position
        handup_pose.position.z += 0.05              # 抬高 5cm
        handup_pose.position.y -= 0.02
        handup_pose.orientation = rpy_to_orientation(self._config.pick_pose)
        pick_q = self._arm_controller.last_joint_q_of_traj(pick_traj)
        handup_traj = self._arm_controller.get_target_traj_by_pose(q0=pick_q, target_pose=handup_pose)

        if handup_traj is None: # 逆解失败，返回None
            rospy.loginfo("calculate_arm_traj, ik handup pose failed!")
            return None, None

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
        traj2 = self._arm_controller.merge_traj(traj2, goback_traj)
        
        return traj1, traj2

    def pick_basket(self)->bool:

        # 执行流程: 轨迹1（原点-->ready点）-->轨迹2（ready点-->抓取点）--抓取--> 
        #          --> 轨迹3（抓取点-->抬手点）-->轨迹4（抬手点-->ready点）--> 轨迹5（ready点-->原点）
        # 合并后  : 轨迹1+轨迹2 ---> 抓取 ---> 轨迹3+轨迹4+轨迹5

        traj1, traj2 = self._calculate_pick_basket_arm_traj()
        if traj1 is None or traj2 is None:
            rospy.logwarn("pick basket fail, calculate_arm_traj failed!")
            return False

        # 设置手臂外部控制
        self._arm_controller.change_arm_ctrl_mode(2)
        
        self._arm_controller.arm_reset()
        time.sleep(5)

        # TODO: TODO: TODO: TODO: 修正 sleep 的时间间隙
        # 1. 执行轨迹1
        print("pick basket: execute traj1")
        self._arm_controller.execute_traj(traj1)
        traj1_time_count = 0.1*len(traj1.joint_trajectory.points)
        time.sleep(traj1_time_count)
        print("执行轨迹1 pick basket: wait for {}s".format(traj1_time_count))

        # 2. 到达抓取点，并灵巧手抓取
        self._hand_controller.open(hand = ControlHand.Hand.Right)
        time.sleep(1.0)
        self._hand_controller.pick(hand = ControlHand.Hand.Right)
        time.sleep(1.0)
        # return True
        # 3. 执行轨迹2
        self._arm_controller.execute_traj(traj2)
        traj2_time_count = 0.1*len(traj2.joint_trajectory.points)
        print("执行轨迹2 pick basket: wait for {}s".format(traj1_time_count))
        time.sleep(traj2_time_count)

        # 手臂模式切换保持姿势
        # self._arm_controller.change_arm_ctrl_mode(0) 
        return True
    def release_basket(self):
        # TODO: 返回篮子
        pass

if __name__ == "__main__":
    rospy.init_node("pick_basket_service")
    # print("config file:", os.path.join(os.path.dirname(os.path.abspath(__file__)), '../config/config.json'))
    pick_basket_service = PickBasketService()
    
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if pick_basket_service.pick_basket():
            rospy.signal_shutdown("Pick basket finished!")
            break
        rate.sleep()
    rospy.logwarn("Exiting...")
    time.sleep(10)    