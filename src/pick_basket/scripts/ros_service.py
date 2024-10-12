#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
import time
import numpy as np
from typing import Tuple
from pick_basket import PickBasketService
from close_to_tag import CloseToTagNode
from dynamic_biped.srv import pickBasket, pickBasketResponse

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
        if self._pick_basket_service.pick_basket() == False:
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
        if self._pick_basket_service.putdown_basket() == False:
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