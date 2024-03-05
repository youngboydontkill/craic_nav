#!/usr/bin/env python
import rospy
import sys
from kuavoRobotSDK import kuavo

if __name__ == "__main__":
    
    kuavo_robot = kuavo("kuavo_robot_3.5_awe")

    # kuavo_robot.set_robot_joller_position(250, 250)

    kuavo_robot.set_robot_joller_position(10, 10)