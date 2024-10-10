#!/usr/bin/env python

import rospy
from apriltag_ros.msg import AprilTagDetection, AprilTagDetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion

# 定义标签ID、大小和位置
basket_tag_id = 0
desktop_tag_id = 1
basket_tag_size = 0.05
desktop_tag_size = 0.05
basket_tag_position = Point(0.40, -0.10, 0.18)
desktop_tag_position = Point(0.4, -0.10, 0.18)
basket_tag_orientation = Quaternion(-0.156287, -0.6561, 0.4210, 0.6064)
desktop_tag_orientation = Quaternion(-0.156287, -0.6561, 0.4210, 0.6064)

def create_mock_detection():
    # 创建篮子标签的检测数据
    basket_tag = AprilTagDetection()
    basket_tag.id.append(basket_tag_id)
    basket_tag.size = [basket_tag_size]
    basket_pose = PoseWithCovarianceStamped()
    basket_pose.header.stamp = rospy.Time.now()
    basket_pose.header.frame_id = "torso"
    basket_pose.pose.pose.position = basket_tag_position
    basket_pose.pose.pose.orientation = basket_tag_orientation
    basket_tag.pose = basket_pose

    # 创建桌面标签的检测数据
    desktop_tag = AprilTagDetection()
    desktop_tag.id.append(desktop_tag_id)
    desktop_tag.size = [desktop_tag_size]
    desktop_pose = PoseWithCovarianceStamped()
    desktop_pose.header.stamp = rospy.Time.now()
    desktop_pose.header.frame_id = "torso" 
    desktop_pose.pose.pose.position = desktop_tag_position
    desktop_pose.pose.pose.orientation = desktop_tag_orientation
    desktop_tag.pose = desktop_pose

    # 构造消息
    msg = AprilTagDetectionArray()
    msg.detections.append(basket_tag)
    msg.detections.append(desktop_tag)
    return msg

def mock_publisher():
    # 初始化ROS节点
    rospy.init_node('mock_apriltag_publisher', anonymous=True)
    pub = rospy.Publisher('/robot_tag_info', AprilTagDetectionArray, queue_size=10)
    
    rate = rospy.Rate(10)  # 设置循环频率为10Hz
    while not rospy.is_shutdown():
        msg = create_mock_detection()  # 每次循环创建新的消息以更新时间戳
        pub.publish(msg)
        rate.sleep()

if __name__ == '__main__':
    try:
        mock_publisher()
    except rospy.ROSInterruptException:
        pass