#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
import math
import time
import numpy as np
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from dynamic_biped.msg import robotHandPosition
from dynamic_biped.srv import changeArmCtrlModeOCS2, changeArmCtrlModeOCS2Request
from dynamic_biped.msg import armTargetPoses
from dynamic_biped.srv import planArmTrajectoryCubicSpline, planArmTrajectoryCubicSplineRequest

class kuavo:
    def __init__(self, name):
        self.name = name
        self.arm_num = 14
        """ ROS """
        # 末端灵巧手控制
        self._pub_hand_pose = rospy.Publisher('/control_robot_hand_position', robotHandPosition, queue_size=10)
        # 手臂关节轨迹        
        self._pub_kuavo_arm_target = rospy.Publisher("/kuavo_arm_target_poses",armTargetPoses, queue_size=10)
        self._pub_arm_traj = rospy.Publisher("/kuavo_arm_traj", JointState, queue_size=10)

        # 切换手臂模式
        self._arm_ctrl_mode_client = rospy.ServiceProxy("/arm_traj_change_mode", changeArmCtrlModeOCS2)

        self._srv_plan_arm_traj_cubicspline = rospy.ServiceProxy('/cubic_spline/plan_arm_trajectory', planArmTrajectoryCubicSpline)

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

    def _pub_kuavo_arm_traj(self, traj_jointstate):
        arm_traj_msg = JointState()

        arm_traj_msg.position = traj_jointstate.position
        self._pub_arm_traj.publish(arm_traj_msg)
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

    def set_arm_traj_position(self, joint_positions:list):
        """ 发布手臂控制命令
        :param joint_positions: list 最终关节的位置
        """
        if len(joint_positions) == self.arm_num:
            arm_traj_msg = JointState()
            arm_traj_msg.header.stamp = rospy.Time.now()
            arm_traj_msg.position = joint_positions

            self._pub_kuavo_arm_traj(arm_traj_msg)
        else:
            rospy.logerr("Invalid number of joint positions provided.")

    def set_kuavo_arm_target_poses(self, times:list, values:list):
        arm_target_poses_msg = armTargetPoses()
        arm_target_poses_msg.times = times
        DEG_TO_RAD = 180 / math.pi
        for i in range(len(values)):
            rads = [v * DEG_TO_RAD for v in values[i]]
            arm_target_poses_msg.values.extend(rads)
        # print("times:", len(arm_target_poses_msg.times))
        # print("values:", len(arm_target_poses_msg.values))
        self._pub_kuavo_arm_target.publish(arm_target_poses_msg)

    def plan_arm_traj_cubicspline(self, times:list, l_r_joint_positions:list):
        rospy.wait_for_service('/cubic_spline/plan_arm_trajectory')
        request = planArmTrajectoryCubicSplineRequest()
        joint_trajectory = JointTrajectory()
        for i in range(len(times)):
            joint_trajectory.points.append(JointTrajectoryPoint())
            joint_trajectory.points[-1].positions = l_r_joint_positions[i]
            joint_trajectory.points[-1].time_from_start = rospy.Duration(times[i])
        request.joint_trajectory = joint_trajectory
        response = self._srv_plan_arm_traj_cubicspline(request)

        return response.success

def deg_to_rad(deg):
    return math.radians(deg)
def test_plan_arm_traj_cubicspline(kuavo_robot:kuavo):
    positions = [
        [deg_to_rad(angle) for angle in [0,0,0,0,0,0,0,-3,-10,-15,-15,20,-10,10]],
        [deg_to_rad(angle) for angle in [0,0,0,0,0,0,0,-6,-20,-25,-25,26,-14,16]],
        [deg_to_rad(angle) for angle in [0,0,0,0,0,0,0,-11,-40,-24,-25,26,-14,16]],
        [deg_to_rad(angle) for angle in [0,0,0,0,0,0,0,-35,-40,-12,-30,4,-14,16]],
        [deg_to_rad(angle) for angle in [0,0,0,0,0,0,0,-35,-20,-5,-55,50,-30,10]],
        [0,0,0,0,0,0,0,-0.78, 0.07, 0.56, -0.69, 1.15, -0.14, -0.02],
        [0,0,0,0,0,0,0,-0.94, 0.095, 0.399, -1.11, 1.14, -0.04, 0.42],
        [0,0,0,0,0,0,0,-0.87, -0.35, 0.12, -1.19, 0.84, -0.45, 0.55]
    ]

    time_from_starts = [4, 6, 8, 10, 12, 14, 16, 18]
    res = kuavo_robot.plan_arm_traj_cubicspline(time_from_starts, positions)
    print("plan_arm_traj_cubicspline result:", res)

if __name__ == "__main__":
    rospy.init_node('kuavo_sdk_demo_node', anonymous=True)
    kuavo_robot = kuavo("kuavo_robot")
    # positions = [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    #             [6, -15 ,0, -16, 17, -14 ,4],
    #             [16, -36 ,-5 ,-34 ,17 ,-14, 4],
    #             [16, -39 ,-17 ,-45 ,17, -14, 4],
    #             [16, -39 ,-17 ,-59 ,6, -17 ,18],
    #             [-13, -28 ,-13 ,-59, 6 ,-17 ,18],
    #             [-11, -20, -5 ,-66, 38 ,-33, 0]]
    
    positions =[[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [-3, -10, -15, -15, 20, -10, 10],
                [-6, -20, -25, -25, 26, -14, 16],
                [-11, -40, -24, -25, 26, -14, 16],
                [-35, -40, -12, -30, 4, -14, 16],
                [-35, -19, -14, -47, 4, -24, 16],
                [-35, -20, -5, -55, 50, -30, 10]]
    values = []
    times = []
    start_time = 2.0
    dt = 0.25
    for i in range(len(positions)):
        times.append(start_time + dt*i)
        q = (np.array(positions[i])/180*np.pi).tolist()
        values.append([0.0]*7 + q)

    kuavo_robot.set_robot_arm_ctl_mode(2)
    # time.sleep(2.0)
    # kuavo_robot.set_kuavo_arm_target_poses(times, values)

    test_plan_arm_traj_cubicspline(kuavo_robot)