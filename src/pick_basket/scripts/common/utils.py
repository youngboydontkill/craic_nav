#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import moveit_msgs.msg
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Quaternion
    
def rpy_from_orientation(ori:Quaternion):
    quat = [ori.x, ori.y, ori.z, ori.w]
    return Rotation.from_quat(quat).as_euler('xyz', degrees=False)

def rpy_to_orientation(rpy:list):
    quat = Rotation.from_euler('xyz', rpy).as_quat()
    return Quaternion(quat[0], quat[1], quat[2], quat[3])

def get_traj_last_joint_q(traj: moveit_msgs.msg.RobotTrajectory) -> list:
    """
        获取轨迹最后一帧的关节角度
    """
    if traj is None or len(traj.joint_trajectory.points) == 0:
            return None
    return traj.joint_trajectory.points[-1].positions


if __name__ == "__main__":
    ori  = Quaternion(-0.30014, -0.60205, 0.629348,0.389272)
    print("ori:", ori.x, ori.y, ori.z, ori.w)
    rpy = rpy_from_orientation(ori)
    print()
    ori = rpy_to_orientation(rpy)
    print(f'rpy: {rpy}, ori: {ori.x}, {ori.y}, {ori.z}, {ori.w}')
