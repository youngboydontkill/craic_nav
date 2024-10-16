#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import rospy
import json
import threading
import time
import numpy as np
import moveit_msgs.msg
from typing import Tuple
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Pose
from rospy_message_converter import json_message_converter
from pydrake.all import StartMeshcat
from kuavoRobotSDK import kuavo
from arm_ik import ArmIk
from bezier_utils import smooth_trajectory_with_bezier

def generate_smooth_trajectory(q0, q_target, duration=2.0, num_points=200):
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
    joint_trajectory.header.stamp = rospy.Time.now()
    
    joint_trajectory.joint_names = ["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]
    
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
        # 合并轨迹时忽略 traj2 的第一个点
        traj = traj1
        for point in traj2.joint_trajectory.points[1:]:
            traj.joint_trajectory.points.append(point)
        return traj  

    def _execute_kuavo_arm_target_poses(self, traj:moveit_msgs.msg.RobotTrajectory, start_time_point) \
        -> Tuple[bool, float]:
        """
         按照 kuavo 的 kuavo_arm_target_poses 接口执行轨迹
         返回执行成功与否，以及预计执行时间
        """
        if len(traj.joint_trajectory.points) == 0:
            return False, 0.0

        print("_execute_kuavo_arm_target_poses, traj:", len(traj.joint_trajectory.points))
        traj = smooth_trajectory_with_bezier(traj, n_points_per_segment=10)
        print("_execute_kuavo_arm_target_poses, smooth traj:", len(traj.joint_trajectory.points))

        times = []
        values = []

        time_point = start_time_point  #  从当前值执行到轨迹的第一个点间隔时间， 尽量宽裕些
        time_cost = start_time_point
        index = 0
        step = 1
        dt = 0.01
        for point in traj.joint_trajectory.points:
            index += 1
            if index % step != 0:
                continue
            time_point += dt  # 轨迹点间隔时间
            time_cost += dt*1.5
            times.append(time_point)
            values.append([0.0]*7 + point.positions)
        
        # 至少保证有一个点
        if len(times) == 0:
            times.append(1.5)
            values.append([0.0]*7 + traj.joint_trajectory.points[0].positions)
        
        # 保证轨迹终点被执行
        if len(traj.joint_trajectory.points) % step != 0:
            times.append(time_point+dt)
            values.append([0.0]*7 + traj.joint_trajectory.points[-1].positions)

        # print("execute_kuavo_arm_target_poses, times:", times)
        # print("execute_kuavo_arm_target_poses, values:", values)
        
        # 调用旧版 Kuavo 手臂轨迹执行接口
        self._kuavo.set_kuavo_arm_target_poses(times, values)
        return True, time_cost

    def _execute_mpc_target_arm(self, traj:moveit_msgs.msg.RobotTrajectory) \
        -> Tuple[bool, float]:
        """
         按照 osc2 的 /humanoid_mpc_target_arm 接口执行轨迹
         返回执行成功与否，以及预计执行时间
        """
        times = []
        values = []
        # TODO: 优化执行
        start_time = 2.0
        index = 0
        for point in traj.joint_trajectory.points:
            index += 1
            if index % 5 != 0:
                continue
            start_time += 0.5
            times.append(start_time)
            values.append([0.0]*7 + point.positions)
        
        if len(times) == 0:
            times.push(1.5)
            values.append(traj.joint_trajectory.points[0].positions)
        # print("execute_traj, times:", times)
        # print("execute_traj, values:", values)
        
        # OSC2 MPC 手臂轨迹执行
        self._kuavo.set_mpc_arm_traj(times, values)

    def _execute_kuavo_arm_traj_thread(self, traj: RobotTrajectory) -> None:
        rate = rospy.Rate(10)  # 10Hz
        try:
            for point in traj.joint_trajectory.points:
                self._set_arm_traj_position([0.0] * 7 + point.positions)
                rate.sleep()
        except Exception as e:
            rospy.logerr(f"Error executing trajectory: {e}")

    def _execute_kuavo_arm_traj(self, traj:moveit_msgs.msg.RobotTrajectory) \
        -> Tuple[bool, float]:        
        """
        按照 kuavo 的 /kuavo_arm_traj 接口发送关节值执行轨迹
        返回执行成功与否，以及预计执行时间
        """
        thread = threading.Thread(target=self._execute_kuavo_arm_traj_thread, args=(traj,))
        thread.start()

        # 计算预计执行时间
        total_time = sum(point.time_from_start.to_sec() for point in traj.joint_trajectory.points)
        
        return True, total_time
    def execute_traj(self, traj:moveit_msgs.msg.RobotTrajectory, start_time_point=1.8) -> Tuple[bool, float]:
        """
         执行手臂轨迹
         返回执行成功与否，以及预计执行时间
        """
        # 旧版 kuavo 接口
        return self._execute_kuavo_arm_target_poses(traj, start_time_point)
        # ocs2 mpc 接口 TODO: 需要测试
        # return self._execute_mpc_target_arm(traj)
        # kuavo 手臂关节控制 TODO: 需要测试
        #return self._execute_kuavo_arm_traj(traj)

    def arm_reset(self):    
        self._kuavo.set_mpc_arm_traj([1.5], [[0,0,0,-0,0,0,0,0,0,0,-0,0,0,0]])
        time.sleep(1.5)
    def get_target_traj_by_pose(self, q0:list, target_pose:Pose, duration=2.0,num_points=200) \
        -> moveit_msgs.msg.RobotTrajectory:
        if q0 is None or target_pose is None:
            return None
        target_arm_q = self._IK(q0, target_pose)
        if target_arm_q is None:
            rospy.loginfo("get_target_traj, ik failed!")
            return None

        # print("num_points:", num_points)    
        # print("ik q:", target_arm_q)
        return self.get_target_traj_by_q(q0=q0, q_target=target_arm_q, duration=duration, num_points=num_points)

    def get_target_traj_by_q(self, q0:list, q_target:list, duration=2.0, num_points=200) \
        -> moveit_msgs.msg.RobotTrajectory:
        if q0 is None or q_target is None:
            return None
        return generate_smooth_trajectory(q0, q_target, duration=duration, num_points=num_points)

    def last_joint_q_of_traj(self, traj: moveit_msgs.msg.RobotTrajectory) -> list: 
        if traj is None or len(traj.joint_trajectory.points) == 0:
            return None
        q = traj.joint_trajectory.points[-1].positions
        # print("arm_q:", q)
        return q       
    def first_joint_q_of_traj(self, traj: moveit_msgs.msg.RobotTrajectory) -> list: 
        if traj is None or len(traj.joint_trajectory.points) == 0:
            return None
        q = traj.joint_trajectory.points[0].positions
        # print("arm_q:", q)
        return q     


def test_pre_programed_traj(arm_controller:ControlArm):
    ready_traj_path = '/root/dev/kuavo_ros_application/src/pick_basket/config/r_ready_traj3.json'
    
    goback_traj_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       '../config/r_goback_traj.json')
    
    ready_traj = arm_controller.load_traj(ready_traj_path)

    arm_controller.change_arm_ctrl_mode(2)
    time.sleep(2.5)
    _, time_cost = arm_controller.execute_traj(ready_traj)
    
def test_pre_defined_traj(arm_controller:ControlArm):
    positions =[[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [-3, -10, -15, -15, 20, -10, 10],
                [-6, -20, -25, -25, 26, -14, 16],
                [-11, -40, -24, -25, 26, -14, 16],
                [-35, -40, -12, -30, 4, -14, 16],
                [-35, -19, -14, -47, 4, -24, 16],
                [-35, -20, -5, -55, 50, -30, 10]]
    
    traj = RobotTrajectory()
    points = []
    for pos in positions:
        point = JointTrajectoryPoint()
        point.positions = pos
        points.append(point)

    joint_trajectory = JointTrajectory()
    joint_trajectory.joint_names = ["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]
    joint_trajectory.points = points
    traj.joint_trajectory = joint_trajectory

    arm_controller.change_arm_ctrl_mode(2)
    time.sleep(2.5)
    _, time_cost = arm_controller.execute_traj(traj)

if __name__ == "__main__":
    rospy.init_node("test_arm_control_node")
    model_file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 
                                       '../../ros_robotModel/biped_s3/urdf/biped_s3_arm.urdf')
    arm_controller = ControlArm(model_file_path)

    # Test pre-programed traj
    test_pre_programed_traj(arm_controller)