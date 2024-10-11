#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
from typing import Tuple
from pick_basket import PickBasketService
from dynamic_biped.srv import pickBasket, pickBasketResponse

class PickBasketRosService:
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('pick_basket_service_node')
        self.service = rospy.Service('pick_basket', pickBasket, self.handle_pick_basket)
        rospy.loginfo("Pick basket service is ready to handle requests.")

        self._pick_basket_service = PickBasketService()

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
        close_result = True # TODO:  调用 rongman 的接口靠近篮子
        if close_result == False:
            return True, "close to desktop fail!"
        
        # 抓取篮子
        if self._pick_basket_service.pick_basket() == False:
            # TODO: 调用 rongman 的接口后退
            return False, "pick basket failed!"

        # TODO: 调用 rongman 的接口后退
        return True, "success"
        
    def pushdown(self, tag_id:int) -> Tuple[bool, str]:
        close_result = True  # TODO:  调用 rongman 的接口靠近篮子
        if close_result == False:
            return True, "close to desktop fail!"
        
        # 放置篮子
        if self._pick_basket_service.pick_basket() == False:
            # TODO: 调用 rongman 的接口后退
            return False, "pushdown basket failed!"

        # TODO: 调用 rongman 的接口后退
        return True, "success"

if __name__ == "__main__":
    try:
        node = PickBasketRosService()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass