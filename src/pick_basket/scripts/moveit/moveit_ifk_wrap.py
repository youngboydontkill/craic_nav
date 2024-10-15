#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import rospy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest,GetPositionFK, GetPositionFKRequest

class MoveItArmIFKWrap:
    def __init__(self, joint_names, gourp_name='r_arm_group', ee_name='r_hand_end_virtual'):
        self._base_link  = 'torso'
        self._ee_name = ee_name
        self._joint_names = joint_names
        self._group_name = gourp_name
    def compute_ik(self, curr_joint_positions, target_ee_pose:Pose, timeout='0.5')->list:
        """
            Compute inverse kinematics for the given pose by MoveIt!.
            Input:
                curr_joint_positions: current joint positions
                target_ee_pose: target end effector pose
            Return the joint positions.
        """
        ik_service = rospy.ServiceProxy('/compute_ik', GetPositionIK)
        ik_request = GetPositionIKRequest()
        ik_request.ik_request.group_name = self._group_name  # set move group name
        ik_request.ik_request.robot_state.joint_state.name = self._joint_names
        ik_request.ik_request.robot_state.joint_state.position = curr_joint_positions

        target_pose_stamped = PoseStamped()
        target_pose_stamped.pose = target_ee_pose
        ik_request.ik_request.pose_stamped = target_pose_stamped  # set target pose
        ik_request.ik_request.timeout = rospy.Duration(timeout)   # timeout

        try:
            ik_response = ik_service(ik_request)
            if ik_response.error_code.val == ik_response.error_code.SUCCESS:
                left_arm_angles_rad   = ik_response.solution.joint_state.position[0:7]    # left arm angles
                right_arm_angles_rad  = ik_response.solution.joint_state.position[15:22]  # right arm angles
                if self._move_group_name == "r_arm_group":
                    return right_arm_angles_rad
                else:
                    return left_arm_angles_rad
            else:
                return None
        except rospy.ServiceException as e:
            rospy.logerr("Service call failed: %s", str(e))
            return None
    def compute_fk(self, joint_positions:list) -> Pose:
        """
            Compute forward kinematics for the given joint positions by MoveIt!.
            joint_positions: list of joint positions in radians
            Returns the pose of the end effector.
        """
        fk_service = rospy.ServiceProxy('/compute_fk', GetPositionFK)
        fk_request = GetPositionFKRequest()
        fk_request.header.frame_id = self._base_link
        fk_request.fk_link_names = [self._ee_name]
        fk_request.robot_state = RobotState()
        fk_request.robot_state.joint_state.name = self._joint_names
        fk_request.robot_state.joint_state.position = joint_positions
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
        
if __name__ == '__main__':
    rospy.init_node("moveit_ik_fk_node")
    q = [-1.0965052836790312, 0.1716298149421535, 1.7004252525707, 0.9599395069488317, -0.805659151005594, -1.1251157643834353, 0.1452965816143362]

    joint_names = ["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]

    arm_ifk = MoveItArmIFKWrap(joint_names)

    print('fk:', arm_ifk.compute_fk(q))