#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os 
import json
import rospy
import threading
import time
import math
import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass
from dynamic_biped.srv import planArmTrajectoryBezierCurve, planArmTrajectoryBezierCurveRequest
from dynamic_biped.msg import bezierCurveCubicPoint, jointBezierTrajectory
from dynamic_biped.srv import changeArmCtrlModeOCS2
from ocs2_msgs.msg import mpc_observation
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from dynamic_biped.msg import planArmState

INIT_ARM_POS = [20, 0, 0, -30, 0, 0, 0, 20, 0, 0, -30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
START_FRAME_TIME = 0
x_shift = START_FRAME_TIME - 1
KEYFRAME_FACTOR = 50

@dataclass
class Point:
    x: float
    y: float

def get_point(x, y):
    return Point(x, y)

class CurveCalculator:
    def __init__(self):
        self.ab_curve_scaling = 0.5

    def get_target_k(self, prev_point, target_point, next_point):
        k = 0
        if ((prev_point.y < target_point.y < next_point.y) or
            (prev_point.y > target_point.y > next_point.y)):
            v1 = get_point(prev_point.x - target_point.x, prev_point.y - target_point.y)
            v2 = get_point(next_point.x - target_point.x, next_point.y - target_point.y)
            
            if v2.x != 0 and abs(v1.x / v2.x - v1.y / v2.y) < 1e-6:  # Use epsilon for float comparison
                k = v1.y / v1.x if v1.x != 0 else 0
            else:
                tmp_point_x = (prev_point.x + target_point.x) / 2.0 - (target_point.x + next_point.x) / 2.0
                tmp_point_y = (prev_point.y + target_point.y) / 2.0 - (target_point.y + next_point.y) / 2.0
                k = tmp_point_y / tmp_point_x if tmp_point_x != 0 else 0
        return k

    def get_control_point(self, prev_point, target_point, next_point):
        left_cp = [0, 0]
        right_cp = [0, 0]
        k = 0
        if prev_point and next_point:
            k = self.get_target_k(prev_point, target_point, next_point)
        
        if prev_point:
            ab_interval = -(target_point.x - prev_point.x)
            left_cp = [
                ab_interval * self.ab_curve_scaling,
                k * (ab_interval * self.ab_curve_scaling)
            ]
        
        if next_point:
            ab_interval = next_point.x - target_point.x
            right_cp = [
                ab_interval * self.ab_curve_scaling,
                k * (ab_interval * self.ab_curve_scaling)
            ]
        
        return [
            [round(left_cp[0], 1), round(left_cp[1], 1)],
            [round(right_cp[0], 1), round(right_cp[1], 1)]
        ]

def add_init_frame(frames):
    action_data = {}
    for frame in frames:
        servos, keyframe, attribute = frame["servos"], frame["keyframe"], frame["attribute"]
        for index, value in enumerate(servos):
            key = index + 1
            if key == 15:
                break
            if key not in action_data:
                action_data[key] = []
                if keyframe != 0 and len(action_data[key]) == 0:
                    if key <= len(INIT_ARM_POS):
                        action_data[key].append([
                            [0, math.radians(INIT_ARM_POS[key-1])],
                            [0, math.radians(INIT_ARM_POS[key-1])],
                            [0, 0],
                ])
            if value is not None:
                CP = attribute[str(key)]["CP"]
                left_CP, right_CP = CP
                action_data[key].append([
                    [round(keyframe/KEYFRAME_FACTOR, 1), math.radians(value)],
                    [round((keyframe+left_CP[0])/KEYFRAME_FACTOR, 1), math.radians(value+left_CP[1])],
                    [round((keyframe+right_CP[0])/KEYFRAME_FACTOR, 1), math.radians(value+right_CP[1])],
                ])
    return action_data

def load_action_frames_file(file_path) -> list:
    if not os.path.exists(file_path):
        rospy.logerr(f"File does not exist: {file_path}")
        return None
    try:
        with open(file_path, "r") as f:
            data = json.load(f)
            if not data:
                return None
        frames = data["frames"]
        action_data = add_init_frame(frames)
        rospy.loginfo(f"Successfully loaded frames from file {file_path}")
        return action_data
    except (IOError, json.JSONDecodeError, KeyError) as e:
        rospy.logerr(f"Error processing file {file_path}: {e}")
        return None

def append_action_frames_rad(action_frames, time_gap, q_target_rad:list):
    q_target_deg = [math.degrees(q) for q in q_target_rad]
    return append_action_frames(action_frames, time_gap, q_target_deg)

def append_action_frames(action_frames, time_gap, q_target:list):
    if len(q_target) != 14:
        print("append_action_frames, q_target should be of length 14!")
        return action_frames
    
    calculator = CurveCalculator()
    for index, value in enumerate(q_target):
        key = index + 1
        keyframe = (time_gap + action_frames[key][-1][0][0])*KEYFRAME_FACTOR
        
        prev_value = math.degrees(action_frames[key][-2][0][1])
        current_value = math.degrees(action_frames[key][-1][0][1])
        
        prev_point = Point(action_frames[key][-2][0][0]*KEYFRAME_FACTOR, prev_value)
        current_point = Point(action_frames[key][-1][0][0]*KEYFRAME_FACTOR, current_value)
        next_point = Point(keyframe,  value)
        
        left_CP, right_CP = calculator.get_control_point(prev_point, current_point, next_point)
        
        end_point = [keyframe/KEYFRAME_FACTOR, math.radians(value)]

        # print(left_CP)
        # print(right_CP)
        # action_frames[key][-1][2] = [round((keyframe+left_CP[0])/KEYFRAME_FACTOR, 1), math.radians(value + left_CP[1])]

        action_frames[key].append([
            end_point,
            [round((keyframe+left_CP[0])/KEYFRAME_FACTOR, 1), math.radians(value + left_CP[1])],
            # end_point
            [round((keyframe+right_CP[0])/KEYFRAME_FACTOR, 1), math.radians(value + right_CP[1])],
        ])
    return action_frames

def last_q_from_action_frames(action_frames) -> list:
    q = []
    for i in action_frames:
        end_point_i = action_frames[i][-1][0][1]
        q.append(end_point_i)
    return q

def get_traj_points_after_seperate_time_q(points_all):
        # 将点拆分为时间和关节位置
        final_message_torque = []
        final_message_time = []
        
        # 取出时间
        for i in range(len(points_all[0])):
            final_message_time.append([points_all[0][i][0]])
        
        # final_message_torque 应该是n个14维的数组
        for i in range(len(points_all[0])): # 18
            final_message_torque.append([])
        for i in range(len(points_all[0])):    # 18
            for j in range(len(points_all)): # 14
                final_message_torque[i].append(points_all[j][i][1])
        return (final_message_time, final_message_torque)


class BezierCurvePlanner():
    def __init__(self):
        """ Variables """
        self._srv_plan_bezier_curve_name = '/bezier/plan_arm_trajectory'
        self._current_arm_joint_state = []
        self.joint_state = JointState()
        self._flag_recv_traj = False
        self._flag_planing = False
        self._arm_traj_state = planArmState()
        self._arm_traj_state.is_finished = False
        self._arm_traj_state.progress = 0

        """ ROS  """
        self.mpc_obs_sub = rospy.Subscriber('/humanoid_mpc_observation', mpc_observation, self._mpc_obs_callback)
        self.kuavo_arm_traj_pub = rospy.Publisher('/kuavo_arm_traj', JointState, queue_size=10)
        self._traj_sub = rospy.Subscriber('/bezier/arm_traj', JointTrajectory, self._traj_callback)
        self._sub_arm_traj_state = rospy.Subscriber("/bezier/arm_traj_state", planArmState, self._arm_traj_state_callback)
        
        """ Thread """
        self.running = True
        self.publish_thread = threading.Thread(target=self.publish_loop)
        self.publish_thread.start()
    def _arm_traj_state_callback(self, msg):
        """ 轨迹规划状态回调函数
        :param msg: planArmState
        """
        if not self._flag_planing:
            return
        
        self._arm_traj_state = msg

    def _traj_callback(self, msg):
        if len(msg.points) == 0:
            return
        point = msg.points[0]
        self.joint_state.name = [
            "l_arm_pitch",
            "l_arm_roll",
            "l_arm_yaw",
            "l_forearm_pitch",
            "l_hand_yaw",
            "l_hand_pitch",
            "l_hand_roll",
            "r_arm_pitch",
            "r_arm_roll",
            "r_arm_yaw",
            "r_forearm_pitch",
            "r_hand_yaw",
            "r_hand_pitch",
            "r_hand_roll",
        ]

        # print("CubicSpline Trajectory Received")

        self.joint_state.position = [math.degrees(pos) for pos in point.positions[:14]]
        self.joint_state.velocity = [math.degrees(vel) for vel in point.velocities[:14]]
        self.joint_state.effort = [0] * 14

    def _mpc_obs_callback(self, msg):
        self._current_arm_joint_state = msg.state.value[24:]
        self._current_arm_joint_state = [round(pos, 2) for pos in self._current_arm_joint_state]
        self._current_arm_joint_state.extend([0] * 14)

    def _filter_data(self, action_data):
        filtered_action_data = {}
        for key, frames in action_data.items():
            filtered_frames = []
            found_start = False
            skip_next = False
            for i in range(-1, len(frames)):
                frame = frames[i]
                if i == len(frames) - 1:
                    next_frame = frame
                else:
                    next_frame = frames[i+1]
                end_time = next_frame[0][0]

                if not found_start and end_time >= START_FRAME_TIME:
                    found_start = True
                    
                    p0 = np.array([0, self._current_arm_joint_state[key-1]])
                    p3 = np.array([next_frame[0][0] - x_shift, next_frame[0][1]])
                    
                    # Calculate control points for smooth transition
                    curve_length = np.linalg.norm(p3 - p0)
                    p1 = p0 + curve_length * 0.25 * np.array([1, 0])  # Move 1/4 curve length to the right
                    p2 = p3 - curve_length * 0.25 * np.array([1, 0])  # Move 1/4 curve length to the left
                    
                    # Create new frame
                    frame1 = [
                        p0.tolist(),
                        p0.tolist(),
                        p1.tolist()
                    ]
                    
                    # Modify next_frame's left control point
                    next_frame[1] = p2.tolist()
                    
                    filtered_frames.append(frame1)
                    skip_next = True
                
                if found_start:
                    if skip_next:
                        skip_next = False
                        continue
                    end_point = [round(frame[0][0] - x_shift, 1), round(frame[0][1], 1)]
                    left_control_point = [round(frame[1][0] - x_shift, 1), round(frame[1][1], 1)]
                    right_control_point = [round(frame[2][0] - x_shift, 1), round(frame[2][1], 1)]
                    filtered_frames.append([end_point, left_control_point, right_control_point])

            filtered_action_data[key] = filtered_frames
        return filtered_action_data

    def change_arm_ctrl_mode(self, arm_ctrl_mode):
        """ 切换手臂规划模式 
        :param control_mode: uint8, # 0: keep pose, 1: auto_swing_arm, 2: external_control 
        :return: bool, 服务调用结果
        """
        result = True
        service_name = 'humanoid_change_arm_ctrl_mode'
        try:
            rospy.wait_for_service(service_name, timeout=0.5)
            change_arm_ctrl_mode = rospy.ServiceProxy(
                service_name, changeArmCtrlModeOCS2
            )
            change_arm_ctrl_mode(control_mode=arm_ctrl_mode)
            rospy.loginfo("Service call successful")
        except rospy.ServiceException as e:
            rospy.loginfo("Service call failed: %s", e)
            result = False
        except rospy.ROSException:
            rospy.logerr(f"Service {service_name} not available")
            result = False
        finally:
            return result
    
    def _create_bezier_request(self, action_data):
        filter_data = self._filter_data(action_data)
        req = planArmTrajectoryBezierCurveRequest()
        for key, value in filter_data.items():
            msg = jointBezierTrajectory()
            for frame in value:
                point = bezierCurveCubicPoint()
                point.end_point, point.left_control_point, point.right_control_point = frame
                msg.bezier_curve_points.append(point)
            req.multi_joint_bezier_trajectory.append(msg)
        req.start_frame_time = START_FRAME_TIME
        req.end_frame_time = filter_data[1][-1][2][0]
        req.joint_names = ["l_arm_pitch", "l_arm_roll", "l_arm_yaw", "l_forearm_pitch", "l_hand_yaw", "l_hand_pitch", "l_hand_roll", "r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]
        return req
    
    def plan(self, action_data, timeout=40):
        req = self._create_bezier_request(action_data)
        service_name = self._srv_plan_bezier_curve_name
        rospy.wait_for_service(service_name)
        try:
            plan_service = rospy.ServiceProxy(service_name, planArmTrajectoryBezierCurve)
            res = plan_service(req)
            time.sleep(0.5)
            self._flag_planing = True
            self.wait_finish(timeout=timeout)  
            self._flag_planing = False
            return res.success
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")
            return False

    def wait_finish(self, timeout=40) -> bool:
        """ 等待轨迹规划完成
        :param timeout: 超时时间，单位秒，默认40秒
        :return: bool
        """
        start_time = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            if self._arm_traj_state.is_finished:
                rospy.loginfo(f"Trajectory execute finished, time cost: {rospy.Time.now().to_sec() - start_time:.2f}")
                return True
            if rospy.Time.now().to_sec() - start_time > timeout:
                rospy.loginfo(f"Trajectory execute timeout, time cost: {rospy.Time.now().to_sec() - start_time:.2f}")
                return False
            rospy.sleep(0.1)  # 防止CPU占用过高

    def publish_loop(self):
        rate = 1000
        while not rospy.is_shutdown() and self.running:
            try:
                if len(self.joint_state.position) == 0:
                    continue
                if not self._flag_planing:
                    continue
                self.kuavo_arm_traj_pub.publish(self.joint_state)
            except Exception as e:
                rospy.logerr(f"Failed to publish arm trajectory: {e}")
            except KeyboardInterrupt:
                break
            time.sleep(1.0 / rate)
def main():
    rospy.init_node("bezier_curve_planner_demo_node")
    planner = BezierCurvePlanner()

    tact_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../config/action_files/right_hand.tact")
    print(tact_path)
    action_frames = load_action_frames_file(tact_path)
    if not action_frames:
        return
    print("last q: ", last_q_from_action_frames(action_frames))
    # append_action_frames(action_frames, 3.50, [0.0]*14)
    print("last q: ", last_q_from_action_frames(action_frames))
    rospy.loginfo("Planning arm trajectory...")
    planner.change_arm_ctrl_mode(2) # change arm control mode
    success = planner.plan(action_frames)
    if success:
        rospy.loginfo("Arm trajectory planned successfully")
    else:
        rospy.logerr("Failed to plan arm trajectory")
    
    rospy.signal_shutdown("Done")
if __name__ == "__main__":

    main()