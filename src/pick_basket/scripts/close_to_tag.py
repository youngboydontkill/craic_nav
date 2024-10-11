import rospy
import numpy as np
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import Pose
from ocs2_msgs.msg import footPose, footPoseTargetTrajectories
from ocs2_msgs.srv import singleStepControl, singleStepControlRequest
from apriltag_ros.msg import AprilTagDetectionArray
import tf2_ros
import geometry_msgs.msg

def call_single_step_control(time_traj, torso_traj):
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

def close_to_tag(expected_close_pose, threshold=[0.05, 0.05, np.radians(5)]):
    """
    Determines if the robot is close enough to a specified pose and plans a trajectory to reach it if not.

    Parameters:
    - expected_close_pose: A Pose object representing the target position and orientation.
    - threshold: A list containing the acceptable deviation in x, y, and yaw (in radians).

    Returns:
    - True if the robot is within the threshold of the target pose, False otherwise.
    """
    
    # Convert tag_pose quaternion to Euler angles
    x = expected_close_pose.position.x
    y = expected_close_pose.position.y
    orientation_q = expected_close_pose.orientation
    orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
    _, _, yaw = euler_from_quaternion(orientation_list)

    # Check if the current position and orientation are within the threshold
    if abs(expected_close_pose.position.x) < threshold[0] and \
       abs(expected_close_pose.position.y) < threshold[1] and \
       abs(yaw) < threshold[2]:
        return True

    # Define maximum step sizes for x, y, and yaw
    max_x_step = 0.15
    max_y_step = 0.05
    max_yaw_step = np.radians(60)  # Convert 60 degrees to radians

    # Calculate the number of steps needed for each component
    x_steps = abs(int(np.ceil(x / max_x_step)))
    y_steps = abs(int(np.ceil(y / max_y_step)))
    yaw_steps = abs(int(np.ceil(yaw / max_yaw_step)))

    # Use the maximum number of steps required for any component
    num_steps = max(x_steps, y_steps, yaw_steps)

    # Calculate step sizes for each component
    x_step_size = x / num_steps
    y_step_size = y / num_steps
    yaw_step_size = yaw / num_steps

    # Plan the trajectory steps
    steps = []
    for i in range(num_steps):
        next_x = (i + 1) * x_step_size
        next_y = (i + 1) * y_step_size
        next_yaw = (i + 1) * yaw_step_size
        
        steps.append([next_x, next_y, 0, next_yaw])
        
    # Prepare time trajectory for a single call
    time_traj = [i * 1.2 for i in range(1, num_steps + 1)]  # Adjust time as needed
    torso_traj = steps

    # Call single_step_control once with all steps
    success = call_single_step_control(time_traj, torso_traj)
    if not success:
        return False

    # Wait for the entire trajectory to complete
    total_time = time_traj[-1] if time_traj else 0
    rospy.sleep(total_time + 0.5)  # Add a small buffer

    return True

def get_tag_pose_in_base_link(tag_id):
    tf_buffer = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buffer)

    try:
        # Wait for the transform to become available
        transform = tf_buffer.lookup_transform('base_link', f'tag_{tag_id}', rospy.Time(0), rospy.Duration(1.0))
        
        # Create a Pose message from the transform
        tag_pose = Pose()
        tag_pose.position.x = transform.transform.translation.x
        tag_pose.position.y = transform.transform.translation.y
        tag_pose.position.z = transform.transform.translation.z
        tag_pose.orientation = transform.transform.rotation
        
        return tag_pose
    except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
        rospy.logerr(f"Failed to get transform: {e}")
        return None

def backward_specify_distance(x:float = -0.08):
    time_traj = [1.2]
    torso_traj = []
    backward_step = [x, 0, 0, 0]
    torso_traj.append(backward_step)
    # Call single_step_control once with all steps
    success = call_single_step_control(time_traj, torso_traj) 
    return success

if __name__ == "__main__":
    rospy.init_node('close_to_tag_node', anonymous=True)
    
    desktop_tag_id = 1  # Assuming the desktop tag ID is 1
    
    while not rospy.is_shutdown():
        # Get the desktop tag pose in base_link frame
        tag_pose = get_tag_pose_in_base_link(desktop_tag_id)
        expected_close_pose = tag_pose
        expected_close_pose.position.x -= 0.05
        expected_close_pose.position.y -= 0.05

        if tag_pose is not None:
            result = close_to_tag(tag_pose)
            if result:
                rospy.loginfo("Successfully reached the tag")
                break
        else:
            rospy.logwarn("Failed to get tag pose. Retrying...")
        
        rospy.sleep(1)  # Wait before trying again
        