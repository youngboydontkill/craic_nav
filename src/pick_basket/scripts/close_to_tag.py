import rospy
import numpy as np
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import Pose
from ocs2_msgs.msg import footPose, footPoseTargetTrajectories
from ocs2_msgs.srv import singleStepControl, singleStepControlRequest
from apriltag_ros.msg import AprilTagDetectionArray
import tf2_ros
import geometry_msgs.msg



class CloseToTagNode:
    def __init__(self, tag_id, expected_offset=[-0.05, -0.05, 0], threshold = [0.1, 0.1, np.radians(30)]) -> None:
        self._tag_id = tag_id
        self._tag_pose = None
        self._expected_offset = expected_offset
        self._threshold = threshold
        self._sub_apriltag = rospy.Subscriber("/robot_tag_info", AprilTagDetectionArray, self._detection_callback)
        self._pub_foot_pose_traj = rospy.Publisher('/humanoid_mpc_foot_pose_target_trajectories', footPoseTargetTrajectories, queue_size=10)

    def _detection_callback(self, msg: AprilTagDetectionArray):
        if not msg.detections:
            return

        for detection in msg.detections:
            if detection.id[0] == self._tag_id:
                self._tag_pose = detection.pose.pose.pose
                break

    def call_single_step_control(self, time_traj, torso_traj):
        single_step_control_srv = rospy.ServiceProxy('/humanoid_single_step_control', singleStepControl)
        req = singleStepControlRequest()
        foot_pose_target_trajectories = footPoseTargetTrajectories()
        foot_pose_target_trajectories.timeTrajectory = time_traj
        footPoseTrajectory = []
        for i in range(len(time_traj)):
            foot_pose_msg = footPose()
            foot_pose_msg.torsoPose = torso_traj[i]
            footPoseTrajectory.append(foot_pose_msg)
        foot_pose_target_trajectories.footPoseTrajectory = footPoseTrajectory
        req.foot_pose_target_trajectories = foot_pose_target_trajectories
        res = single_step_control_srv(req)
        rospy.sleep(0.5) # wait the trajectory to be executed
        if not res.success:
            print(res.message)
        return res.success
    
    def _check_threshold(self, x, y, yaw):
        return abs(x) < self._threshold[0] and abs(y) < self._threshold[1] and abs(yaw) < self._threshold[2]

    def close_to_tag(self):
        # Define maximum step sizes for x, y, and yaw
        max_x_step = 0.14
        max_y_step = 0.04
        max_yaw_step = np.radians(30)
        while True:
            # Convert tag_pose quaternion to Euler angles
            x = round(self._tag_pose.position.x + self._expected_offset[0], 3)
            y = round(self._tag_pose.position.y + self._expected_offset[1], 3)
            orientation_q = self._tag_pose.orientation
            orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            _, _, yaw = euler_from_quaternion(orientation_list)
            yaw = round(yaw + self._expected_offset[2], 3)

            print(f"x: {x}, y: {y}, yaw: {yaw}")
            if self._check_threshold(x, y, yaw):
                break

            # Calculate the number of steps needed for each component
            x_steps = abs(int(np.ceil(x / max_x_step)))
            y_steps = abs(int(np.ceil(y / max_y_step)))
            yaw_steps = abs(int(np.ceil(yaw / max_yaw_step)))

            # Use the maximum number of steps required for any component
            num_steps = max(x_steps, y_steps, yaw_steps)

            # Calculate step sizes for each component
            x_step_size = x / num_steps if abs(x) > max_x_step else x
            y_step_size = y / num_steps if abs(y) > max_y_step else y
            yaw_step_size = yaw / num_steps if abs(yaw) > max_yaw_step else yaw

            # Plan the trajectory steps
            steps = []
            for i in range(num_steps):
                next_x = min((i + 1) * x_step_size, x)
                next_y = min((i + 1) * y_step_size, y)
                next_yaw = min((i + 1) * yaw_step_size, yaw)
                
                steps.append([round(next_x, 3), round(next_y, 3), 0, round(next_yaw, 3)])

            # Add the last step (only if it's different from the last calculated step)
            steps.append([round(x, 3), round(y, 3), 0, round(yaw, 3)])

            # Prepare time trajectory for a single call
            time_traj = [i * 1.2 for i in range(1, len(steps) + 1)]  # Adjust time as needed
            torso_traj = steps

            # Call single_step_control once with all steps
            self.call_single_step_control(time_traj, torso_traj)
 
            print(torso_traj)
            # Wait for the entire trajectory to complete
            total_time = time_traj[-1] if time_traj else 0
            rospy.sleep(total_time + 0.5)  # Add a small buffer

    def backward_specify_distance(self):
        backward_single_step = [-0.08, 0, 0, 0]
        dt = 1.2
        time_traj = [dt]
        torso_traj = []
        torso_traj.append(backward_single_step)

        self.call_single_step_control(time_traj, torso_traj)



if __name__ == "__main__":
    rospy.init_node('close_to_tag_node', anonymous=True)
    
    desktop_tag_id = 1  # Assuming the desktop tag ID is 1
    close_to_tag_node = CloseToTagNode(desktop_tag_id)
    while not rospy.is_shutdown():
        import time
        time.sleep(1)
        close_to_tag_node.close_to_tag()
        rospy.sleep(10)
        close_to_tag_node.backward_specify_distance()      
        break
