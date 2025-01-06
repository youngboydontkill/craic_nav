#!/usr/bin/env python3

import rospy
from apriltag_ros.msg import AprilTagDetectionArray
from std_msgs.msg import Header

def tag_detection_callback(msg):
    """
    回调函数，处理每次接收到的AprilTag检测信息
    """
    if len(msg.detections) == 0:
        rospy.loginfo("没有检测到AprilTag")
        return
    
    for detection in msg.detections:
        tag_id = detection.id[0]  # 标签的ID
        pose = detection.pose.pose.pose.position  # 标签的位置
        rospy.loginfo(f"检测到标签 ID: {tag_id}")
        rospy.loginfo(f"位置: x={pose.x}, y={pose.y}, z={pose.z}")
        # 角度偏移不易测出，这里先做注释
        # orientation = detection.pose.pose.pose.orientation
        # rospy.loginfo(f"旋转: x={orientation.x}, y={orientation.y}, z={orientation.z}, w={orientation.w}")

def apriltag_detection_node():
    """
    初始化ROS节点并订阅/tag_detections话题
    """
    # 初始化ROS节点
    rospy.init_node('apriltag_detection_node', anonymous=True)
    
    # 订阅/tag_detections话题来接收AprilTag检测结果
    rospy.Subscriber("/tag_detections", AprilTagDetectionArray, tag_detection_callback)

    # 设置循环频率，防止节点过早退出
    rospy.spin()

if __name__ == "__main__":
    try:
        apriltag_detection_node()
    except rospy.ROSInterruptException:
        pass
