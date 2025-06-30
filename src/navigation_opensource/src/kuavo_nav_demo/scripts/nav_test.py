#!/usr/bin/env python
import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

def send_goal():
    rospy.init_node('send_goal_action_client')
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    rospy.loginfo("Waiting for move_base action server...")
    client.wait_for_server()
    rospy.loginfo("Connected to move_base action server")
    i = 0

    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()

    goal.target_pose.pose.position.x = 1.869588017463684
    goal.target_pose.pose.position.y = -3.032538414001465
    goal.target_pose.pose.position.z = 0.0

    goal.target_pose.pose.orientation.x = 0.0
    goal.target_pose.pose.orientation.y = 0.0
    goal.target_pose.pose.orientation.z = -0.6799458398974885
    goal.target_pose.pose.orientation.w = 0.7332623369614036
    rospy.sleep(20.0)  # 等待20秒
    rospy.loginfo("Sending goal to move_base")
    if i == 0:
        i=i+1
        client.send_goal(goal)

    client.wait_for_result()
    result = client.get_result()
    rospy.loginfo("Result: %s", result)



if __name__ == '__main__':
    try:
        send_goal()
    except rospy.ROSInterruptException:
        pass
