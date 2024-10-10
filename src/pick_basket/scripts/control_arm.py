#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
import json
import numpy as np
import moveit_msgs.msg
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Pose
from rospy_message_converter import json_message_converter
from pydrake.all import StartMeshcat
from kuavoRobotSDK import kuavo
from arm_ik import ArmIk

def generate_smooth_trajectory(q0, q_target, duration=5.0, num_points=20):
    """
    生成从q0到q_target的平滑关节空间轨迹。
    
    参数:
        q0 (list of float): 起始关节角度列表。
        q_target (list of float): 目标关节角度列表。
        duration (float): 轨迹总持续时间（秒）。
        num_points (int): 轨迹中的点数。
        
    返回:
        RobotTrajectory: 包含平滑轨迹的RobotTrajectory对象。
    """
    # 确保输入是numpy数组
    q0 = np.array(q0)
    q_target = np.array(q_target)
    
    # 计算每个点的时间间隔
    time_step = duration / (num_points - 1)
    
    # 生成轨迹点
    t = np.linspace(0, 1, num_points)
    traj_points = [q0 + (q_target - q0) * ti for ti in t]
    
    # 创建JointTrajectory消息
    joint_trajectory = JointTrajectory()
    joint_trajectory.header.stamp = rospy.Time.now()  # 设置当前时间戳
    
    # 假设我们知道关节名称，这里需要根据你的机器人设置
    joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7"]
    joint_trajectory.joint_names = joint_names
    
    # 填充轨迹点
    for i, point in enumerate(traj_points):
        traj_point =JointTrajectoryPoint()
        traj_point.positions = point.tolist()
        traj_point.time_from_start = rospy.Duration(i * time_step)
        joint_trajectory.points.append(traj_point)
    
    # 创建RobotTrajectory消息
    robot_trajectory = RobotTrajectory()
    robot_trajectory.joint_trajectory = joint_trajectory
    
    return robot_trajectory

class ControlArm(object):
    def __init__(self, model_file_path):
        self._kuavo = kuavo("control_arm_traj")
        end_frames_name = ['torso', 'l_hand_end_virtual', 'r_hand_end_virtual']
        meshcat = StartMeshcat()
        self._arm_ik = ArmIk(model_file_path, end_frames_name, meshcat)
        self._arm_ik.init_state(0.0, 0.0, [0] * 14)
    def _IK(self, q0:list, target_pose:Pose)->list:
        ik_joint_q = None
        arm_joint_state = [0.0]*7 + q0
        self._arm_ik.set_arm_joint_state(arm_joint_state)
        curr_q = self._arm_ik.curr_q()
        arm_q = self._arm_ik.computeArmIK(curr_q, None, target_pose)
        if arm_q is not None:
            ik_joint_q = arm_q[-7:]

        return  ik_joint_q
    def change_arm_ctrl_mode(self, control_mode)->bool:
        """
        - 修改手臂控制模式，control_mode 有三种模式
        - 0: keep pose 保持姿势 
        - 1: auto_swing_arm 行走时自动摆手，切换到该模式会自动运动到摆手姿态
        - 2: external_control 外部控制，手臂的运动由外部控制
        """
        return self._kuavo.set_robot_arm_ctl_mode(control_mode)    
    
    def load_traj(self, path: str) -> moveit_msgs.msg.RobotTrajectory:
        """加载轨迹
        """
        with open(path, "r") as f:
            traj = json.load(f)
        traj = json_message_converter.convert_json_to_ros_message("moveit_msgs/RobotTrajectory", traj)
        # print(f'轨迹已从{path}中加载')
        return traj

    def merge_traj(self, traj1, traj2) -> moveit_msgs.msg.RobotTrajectory:
        # TODO: 合并轨迹
        traj = traj1
        for point in traj2.joint_trajectory.points:
            traj.joint_trajectory.points.append(point)
        return traj    

    def execute_traj(self, traj:moveit_msgs.msg.RobotTrajectory):
        times = []
        values = []
        # TODO: 优化
        start_time = 0.0
        for point in traj.joint_trajectory.points:
            start_time += 0.1
            times.append(start_time)
            values.append([0.0]*7 + point.positions)

        # 执行轨迹
        # print("execute_traj, times:", times)
        # print("execute_traj, values:", values)
        self._kuavo.set_arm_traj_position(times, values)

    def arm_reset(self):    
        self._kuavo.set_arm_traj_position([1], [[20,0,0,-30,0,0,0,20,0,0,-30,0,0,0]])
    def get_target_traj_by_pose(self, q0:list, target_pose:Pose) \
        -> moveit_msgs.msg.RobotTrajectory:
        if q0 is None or target_pose is None:
            return None
        target_arm_q = self._IK(q0, target_pose)
        if target_arm_q is None:
            rospy.logwarn("get_target_traj, ik failed!")
            return None

        # print("ik q:", target_arm_q)
        return self.get_target_traj_by_q(q0=q0, q_target=target_arm_q)

    def get_target_traj_by_q(self, q0:list, q_target:list) \
        -> moveit_msgs.msg.RobotTrajectory:
        if q0 is None or q_target is None:
            return None
        # TODO: 生成 q0 到 q_target 的轨迹
        return generate_smooth_trajectory(q0, q_target)
        return None

    def last_joint_q_of_traj(self, traj: moveit_msgs.msg.RobotTrajectory) -> list: 
        if traj is None or len(traj.joint_trajectory.points) == 0:
            return None
        q = traj.joint_trajectory.points[-1].positions
        # print("arm_q:", q)
        return q       