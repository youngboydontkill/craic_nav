#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy

from ocs2_msgs.msg import mpc_target_trajectories
from ocs2_msgs.msg import mpc_observation, mpc_input, mpc_state
from dynamic_biped.msg import robotHandPosition
from dynamic_biped.srv import changeArmCtrlModeOCS2, changeArmCtrlModeOCS2Request

class kuavo:
    def __init__(self, name):
        self.name = name
        self.observation_time = 0
        """ ROS """
        # 末端灵巧手控制
        self._pub_hand_pose = rospy.Publisher('/control_robot_hand_position', robotHandPosition, queue_size=10)
        # 手臂关节轨迹        
        self.sub_obs = rospy.Subscriber("/humanoid_mpc_observation", mpc_observation, self._observationCallback)
        self.pub_arm_target = rospy.Publisher("/humanoid_mpc_target_arm", mpc_target_trajectories, queue_size=10)

        # 切换手臂模式
        self._arm_ctrl_mode_client = rospy.ServiceProxy("/humanoid_change_arm_ctrl_mode", changeArmCtrlModeOCS2)
    
    def _observationCallback(self,data):
        self.observation_time = data.time
    def _srv_changeArmCtrlMode(self, control_mode)->bool:
        try:
            request = changeArmCtrlModeOCS2Request()
            request.control_mode = control_mode

            response = self._arm_ctrl_mode_client(request)

            return response.result

        except rospy.ServiceException as e:
            rospy.logerr(f"changeArmCtrlMode Service call failed: {e}")
            return False
    def _pub_hand_position(self, left_hand_pos:list, right_hand_pos:list):
        msg = robotHandPosition()
        msg.left_hand_position = left_hand_pos
        msg.right_hand_position = right_hand_pos
        self._pub_hand_pose.publish(msg)

    def _pub_arm_traj(self, times:list, values:list):
        if self.observation_time == 0:
            rospy.logwarn("waiting for observation")
        else:
            if len(times) != len(values):
                rospy.logwarn("length of times and values are not equal")
                return
            else:
                send_msg = mpc_target_trajectories()
                for i in range(len(times)):
                    # print("observation_time:", self.observation_time)
                    times[i] += self.observation_time
                    state = mpc_state()
                    input = mpc_input()
                    state.value = values[i]
                    input.value = values[i]
                    send_msg.inputTrajectory.append(input)
                    send_msg.stateTrajectory.append(state)
                    send_msg.timeTrajectory.append(times[i])
                # print("publish arm trajectory:", send_msg)
                self.pub_arm_target.publish(send_msg)

    def set_robot_arm_ctl_mode(self, control_mode)->bool:
        """ 切换手臂规划模式 
        :param control_mode: uint8, # 0: keep pose, 1: auto_swing_arm, 2: external_control 
        :return: bool, 服务调用结果
        """
        result = self._srv_changeArmCtrlMode(control_mode)
        rospy.loginfo(f"Service call /arm_traj_change_mode call mode:{control_mode}, result: {result}")
        return result

    def set_end_hand(self, left_hand_position, right_hand_position):
        """ 设置机器人的灵巧手
        :param left_hand_position: [uint8]*6
        :param right_hand_position:[uint8]*6 
        """
        self._pub_hand_position(left_hand_position, right_hand_position)

    def set_arm_traj_position(self, times:list, values:list):
        """ 设置手臂轨迹
        :param times: [float]
        :param values: [float]
        """
        self._pub_arm_traj(times, values)