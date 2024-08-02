import subprocess
import rospy
import os
import sys

script_dir = os.path.dirname(os.path.abspath(__file__))

def run_ros_node():
    try:
        subprocess.run(["python3", script_dir + "/pick_apriltag_sponge_demo.py"], check=True)
    except subprocess.CalledProcessError as e:
        print(f"Error running ROS node: {e}")

if __name__ == "__main__":
    rospy.init_node("pick_apriltag_sponge_demo", anonymous=True)
    run_ros_node()
