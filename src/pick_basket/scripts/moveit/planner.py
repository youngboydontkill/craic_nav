#!/usr/bin/env python3
# -*- coding: UTF-8 -*-

import os
import rospy
import json
import time
import numpy as np
import rospy_message_converter.json_message_converter
from geometry_msgs.msg import Pose,  Point, Quaternion, PoseStamped
from moveit_msgs.msg import RobotTrajectory,RobotState
from moveit_wrap import MoveitWrapBase
from nav_msgs.msg import Path
from std_msgs.msg import Header

from moveit_ifk_wrap import MoveItArmIFKWrap
def dump_traj(
        traj1: RobotTrajectory,
        file_name: str = None
    ) -> None:
        """ 存入轨迹 """
        traj = rospy_message_converter.json_message_converter.convert_ros_message_to_json(traj1)
        file_name = file_name + ".json"
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), file_name)
        with open(path, "w") as f:
            json.dump(traj, f)
        rospy.loginfo("轨迹保存到{}".format(path))


class MoveitPlanner(MoveitWrapBase):
    """ 规划器 """
    _instance = None

    def __new__(cls, *args, **kwargs):
        if not cls._instance:
            cls._instance = super(MoveitPlanner, cls).__new__(cls)
        return cls._instance

    def __init__(self, config_file):
        # 确保只初始化一次
        if not hasattr(self, 'initialized'):
            print("Planner init")
            super().__init__(config_file)
            self.initialized = True  # 标记已经初始化
    
    def _min_variance_traj(self, trajs: list) -> RobotTrajectory:
        """计算最小方差轨迹
        
        :param trajs: 轨迹数组
        :return: 具有最小方差的轨迹
        """
        if not trajs:
            rospy.logwarn("未检测到轨迹")
            return None
        
        variances = np.zeros(len(trajs)).tolist()
        position_matrix = []
        for i, traj in enumerate(trajs):
            points = traj.joint_trajectory.points
            for point in points:
                position_matrix.append(point.positions)
            position_matrix_T = np.array(position_matrix).T
            for positions in position_matrix_T:
                variances[i] += np.var(positions)
            rospy.loginfo("第{}条轨迹方差：{}".format(i+1, variances[i]))
        
        rospy.loginfo("选中第{}条轨迹, 方差值:{}".format(variances.index(min(variances))+1, min(variances)))
        return trajs[variances.index(min(variances))]
    
    def set_start_state(self, joints: list) -> None:
        """ 设定起始关节状态 """
        start_state = RobotState()
        start_state.joint_state.header.frame_id = self.config.planning_frame
        start_state.joint_state.header.stamp = rospy.Time.now()
        start_state.joint_state.name = self.config.joint_name
        start_state.joint_state.position = joints
        self._move_group.set_start_state(start_state)

    def plan_to_target_joints(
        self,
        joints: list,
        optimize=True
    ) -> RobotTrajectory:
        """规划关节目标位置
        
        :param joints: 目标关节位置
        :param optimize: 是否开启优化
        :return: 规划的轨迹，失败返回None
        """

        self._move_group.set_joint_value_target(joints)
        trajs = []
        for i in range(self.config.num_planning):
            rospy.loginfo("第{}次关节空间规划".format(i+1))
            (success, traj, *_) = self._move_group.plan()
            if success:
                rospy.loginfo("第{}次规划成功".format(i+1))
                trajs.append(traj)
            else:
                rospy.logwarn("第{}次规划失败".format(i+1))
        
        if not trajs:
            rospy.logerr("规划失败")
            return None
        
        min_variance_traj = self._min_variance_traj(trajs)
        if optimize:
            pass #TODO
        
        return traj
    
    def plan_to_target_pose(
        self,
        pose: Pose,
        optimize=True
    ) -> RobotTrajectory:
        """规划笛卡尔目标位置
        
        :param pose: 目标笛卡尔位置
        :param wait: 是否等待仿真执行
        :param optimize: 是否开启优化
        :return: 已优化轨迹，失败返回None
        """

        self._move_group.set_pose_target(pose)
        trajs = []
        for i in range(self.config.num_planning):
            rospy.loginfo("第{}次笛卡尔空间规划".format(i+1))
            (success, traj, *_) = self._move_group.plan()
            if success:
                rospy.loginfo("第{}次规划成功".format(i+1))
                trajs.append(traj)
            else:
                rospy.logwarn("第{}次规划失败".format(i+1))

        if not trajs:
            rospy.logerr("规划失败")
            return None
        
        min_variance_traj = self._min_variance_traj(trajs)
        if optimize:
            pass #TODO
        
        return traj
    
    def compute_cartesian_path(self, waypoints, eef_step=0.01):
        """
        计算给定的pose列表的笛卡尔路径
        """
        return self.move_group.compute_cartesian_path(waypoints, eef_step)


class EEPosePublisher:
    def __init__(self, path_topic='/ee_path'):
        # 创建 Path 发布者
        self.path_pub = rospy.Publisher(path_topic, Path, queue_size=10)

        # 设置路径消息的头信息
        self.path = Path()
        self.path.header = Header()

    def add_pose_to_path(self, pose):
        # 创建一个 PoseStamped 消息
        pose_stamped = PoseStamped()
        pose_stamped.header = self.path.header
        pose_stamped.header.frame_id = 'torso'
        pose_stamped.pose = pose

        # 将 PoseStamped 添加到路径中
        self.path.poses.append(pose_stamped)

    def publish_path(self):
        self.path_pub.publish(self.path)

def angle_to_rad(angle_list: list) -> list:
    """ 角度转变为弧度 """
    return (np.array(angle_list)/180*np.pi).tolist()

def gen_pre_defined_traj(planner: MoveitPlanner, positions):
    traj = RobotTrajectory()
    traj.joint_trajectory.joint_names =  ["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]
    for index in range(0, len(positions)-1):
        planner.set_start_state(angle_to_rad(positions[index]))
        traj1 = planner.plan_to_target_joints(angle_to_rad(positions[index+1]))
        if traj1 is not None:
            for j in traj1.joint_trajectory.points:
                traj.joint_trajectory.points.append(j)
        index += 1   
    return traj

if __name__ == "__main__":
    rospy.init_node("moveit_planner_node")
    planner = MoveitPlanner('/root/dev/kuavo_ros_application/src/pick_basket/config/moveit_config.json')
    
    joint_names = ["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]
    arm_ifk = MoveItArmIFKWrap(joint_names)

    rospy.set_param('~cartesian', True)
    # 定义所有给定的 ee_pose 为 Pose 对象
    positions = [
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [4.89, -15.59, 0.41, -0.16, -0.08, 0.05, 0.04],
        [2.65, -24.78, -3.22, -0.03, -0.03, -0.04, -0.0],
        [-4.04, -34.34, -9.65, -0.1, -0.09, -0.11, -0.01],
        [-10.74, -43.91, -16.08, -0.17, -0.16, -0.19, -0.02],
        [-17.43, -53.47, -22.51, -0.23, -0.22, -0.26, -0.03],
        [-24.13, -63.03, -28.94, -0.3, -0.28, -0.34, -0.03],
        [-30.82, -72.59, -35.37, -0.37, -0.35, -0.41, -0.04],
        [-32.99, -73.16, -35.35, -2.98, 1.04, -1.59, 2.09],
        [-32.96, -69.48, -32.05, -8.95, 3.13, -4.76, 6.26],
        [-32.94, -65.8, -28.76, -14.92, 5.22, -7.93, 10.43],
        [-32.91, -62.12, -25.46, -20.88, 7.31, -11.11, 14.61],
        [-32.89, -58.45, -22.16, -26.85, 9.39, -14.28, 18.78],
        [-32.86, -54.77, -18.87, -32.81, 11.48, -17.46, 22.96],
        [-33.36, -49.86, -17.99, -34.27, 18.26, -17.54, 20.26],
        [-33.83, -43.01, -16.65, -35.97, 26.61, -16.93, 16.6],
        [-34.31, -36.16, -15.31, -37.67, 34.95, -16.33, 12.94],
        [-34.79, -29.31, -13.96, -39.37, 43.3, -15.72, 9.28],
        [-35.26, -22.46, -12.62, -41.07, 51.65, -15.11, 5.62],
        [-35.74, -15.61, -11.27, -42.77, 60.0, -14.5, 1.96],
        [-36.21, -8.76, -9.93, -44.46, 68.34, -13.89, -1.7],
        [-37, -5, -9, -45, 73, -14, -4]
    ]
    ee_poses = []
    for position in positions:
        q = angle_to_rad(position)
        pose_stamped = arm_ifk.compute_fk(q)
        ee_poses.append(pose_stamped.pose)
        print(pose_stamped.pose)

    # 生成预设轨迹
    pre_defined_traj  = gen_pre_defined_traj(planner, positions)
    dump_traj(pre_defined_traj, file_name='pre_defined_traj')
    exit(0)
    
    planner.set_start_state([0.0]*7)
    fraction = 0.0
    attempts =  1
    while fraction < 1.0 and attempts < 100:
        traj,fraction = planner.compute_cartesian_path(ee_poses, 0.01)
        if fraction < 1.0:
            print("path fraction:", fraction)
        attempts += 1
        print("attempts:", attempts)
    dump_traj(traj, file_name='ready')
    
    
    # print("path:", traj)
    print("path len:", len(traj.joint_trajectory.points))
    planner.move_group.execute(traj, wait=True)

    ref_ee_pose_pub = EEPosePublisher(path_topic='ee_pose/refrence_path')
    real_ee_pose_pub = EEPosePublisher(path_topic='ee_pose/real_path')

    for pose in ee_poses:
        ref_ee_pose_pub.add_pose_to_path(pose)

    for p in traj.joint_trajectory.points:
        pose_stamped = arm_ifk.compute_fk(p.positions) 
        if pose_stamped is not None:
            real_ee_pose_pub.add_pose_to_path(pose_stamped.pose)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        ref_ee_pose_pub.publish_path()
        real_ee_pose_pub.publish_path()
        rate.sleep()
          