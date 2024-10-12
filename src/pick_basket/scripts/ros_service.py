#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import sys
import rospy
import time
import numpy as np
from typing import Tuple
from pick_basket import PickBasketService
from close_to_tag import CloseToTagNode
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), ""))
from common.config import Config
from geometry_msgs.msg import Pose, Point, Quaternion
from dynamic_biped.srv import pickBasket, pickBasketResponse
from apriltag_ros.msg import AprilTagDetectionArray

class PickBasketRosService:
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('pick_basket_service_node')
        self.service = rospy.Service('pick_basket', pickBasket, self.handle_pick_basket)
        rospy.loginfo("Pick basket service is ready to handle requests.")

        self._pick_basket_service = PickBasketService()
        expected_offset=[-0.5941477310174345, -0.05, 0] # xyz
        threshold = [0.05, 0.05, np.radians(20)]
        self._robot_control = CloseToTagNode(tag_id=1, expected_offset=expected_offset, threshold=threshold)

        self._config = Config(os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                           '../config/config.json'))
        """ Config Variables """
        self._tag_pose = Pose()
        self._tag_pose.position = Point(0.431445, -0.079152, 0.218723)
        self._tag_pose.orientation = Quaternion(0, 0, 0, 1)
        self._has_apriltag = False

        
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
        
    def handle_pick_basket(self, req):
        res = pickBasketResponse()
        res.result = True
        res.message = "success"
        # 根据请求执行动作
        if req.action == 0:    # 抓取
            rospy.loginfo(f"Attempting to pick basket with tag ID: {req.tag_id}")
            res.result, res.message = self.pick(tag_id=req.tag_id)
        elif req.action == 1:  # 放置
            rospy.loginfo(f"Attempting to place basket with tag ID: {req.tag_id}")
            res.result, res.message = self.pushdown(tag_id=req.tag_id)
        else:
            rospy.logerr("Unknown action requested.")
            res.result = False
            res.message = "Invalid action"
            
        return res

    def pick(self, tag_id:int) -> Tuple[bool, str]:
        # 靠近桌子， 到达可抓取范围
        self._robot_control.close_to_tag_step_by_step()
        rospy.loginfo(f"Attempting to pick basket, close to desktop finish!")
        # 抓取篮子
        fixed_position = Point(0.431445, -0.079152, 0.178723) # 固定位置
        if self._pick_basket_service.pick_basket(pick_position = fixed_position) == False:
            self._robot_control.backward_specify_distance(-0.5) # 往后退！
            return False, "pick basket failed!"
        
        # 固定手臂
        self._pick_basket_service.set_arm_fixed()
        time.sleep(0.5)
        rospy.loginfo(f"Attempting to pick basket, pick finish, backward!")
        self._robot_control.backward_specify_distance(-0.5) # 往后退！
        return True, "success"
        
    def pushdown(self, tag_id:int) -> Tuple[bool, str]:
        # 靠近桌子， 到达可抓取范围
        self._robot_control.close_to_tag_step_by_step()
        rospy.loginfo(f"Attempting to pushdown basket, close to desktop finish!")
        # 放置篮子
        fixed_position = Point(0.431445, -0.079152, 0.188723) # 固定位置
        if self._pick_basket_service.putdown_basket(putdown_position=fixed_position) == False:
            self._robot_control.backward_specify_distance(-0.5) # 往后退！
            return False, "pushdown basket failed!"

        rospy.loginfo(f"Attempting to pushdown basket, pushdown finish, backward!")
        self._robot_control.backward_specify_distance(-0.5) # 往后退！

        # 手臂控制恢复摆手
        self._pick_basket_service.set_arm_flexible()
        return True, "success"

if __name__ == "__main__":
    try:
        node = PickBasketRosService()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass