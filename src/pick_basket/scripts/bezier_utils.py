#!/usr/bin/env python

import rospy
import json
import numpy as np
from scipy.special import binom
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from rospy_message_converter import json_message_converter

def load_traj( path: str) -> RobotTrajectory:
    """加载轨迹
    """
    with open(path, "r") as f:
        traj = json.load(f)
    traj = json_message_converter.convert_json_to_ros_message("moveit_msgs/RobotTrajectory", traj)
    # print(f'轨迹已从{path}中加载')
    return traj

def bernstein(n, i, t):
    """ Bernstein polynomial """
    return binom(n, i) * (t ** i) * ((1 - t) ** (n - i))

def bezier_curve(control_points, n_points=50):
    """ Generate points on a Bezier curve given control points """
    n = len(control_points) - 1
    t_values = np.linspace(0, 1, n_points)
    curve_points = []
    for t in t_values:
        point = sum([bernstein(n, i, t) * cp for i, cp in enumerate(control_points)])
        curve_points.append(point)
    return curve_points

def smooth_trajectory_with_bezier(robot_trajectory, n_points_per_segment=10):
    # 获取关节名称
    joint_names = robot_trajectory.joint_trajectory.joint_names
    
    # 初始化平滑后的轨迹点列表
    smoothed_points = {name: [] for name in joint_names}
    
    # 对于每个关节，提取原始轨迹点并进行贝塞尔曲线平滑
    for joint_name in joint_names:
        original_points = [point.positions[joint_names.index(joint_name)] for point in robot_trajectory.joint_trajectory.points]
        smoothed_points[joint_name] = bezier_curve(original_points, n_points=len(original_points) * n_points_per_segment)

    # 创建新的轨迹
    new_trajectory = RobotTrajectory()
    new_trajectory.joint_trajectory.joint_names = joint_names

    # 确定所有关节中最大的点数
    max_points = max(len(smoothed_points[joint_name]) for joint_name in joint_names)

    # 为每个时间步添加到新的轨迹
    for i in range(max_points):
        new_point = JointTrajectoryPoint()
        new_point.positions = [smoothed_points[joint_name][i % len(smoothed_points[joint_name])] for joint_name in joint_names]
        # 这里可以设置时间戳，假设均匀分布的时间
        new_point.time_from_start = rospy.Duration(i / float(n_points_per_segment))
        new_trajectory.joint_trajectory.points.append(new_point)

    return new_trajectory

def main():
    # 初始化ROS节点
    rospy.init_node('trajectory_smoothing_example', anonymous=True)

    # 创建一个简单的示例轨迹
    traj =  load_traj("/root/dev/kuavo_ros_application/src/pick_basket/config/r_ready_traj.json")

    # 平滑轨迹
    smoothed_trajectory = smooth_trajectory_with_bezier(traj, n_points_per_segment=10)

    # 输出平滑后的轨迹点
    for point in smoothed_trajectory.joint_trajectory.points:
        print(f"Position: {point.positions}, Time from start: {point.time_from_start.to_sec()}")

if __name__ == '__main__':
    main()