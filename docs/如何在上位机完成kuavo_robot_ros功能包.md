# kuavo_robot_ros功能包完成过程如下
```bash
# 建立workspace（此步骤可跳过）
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src/
catkin_init_workspace 
cd ..
catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc

# （一） 在catkin_ws/src/下创建功能包
catkin_create_pkg kuavo_robot_ros roscpp rospy

# （二） 创建launch
cd kuavo_robot_ros
mkdir launch 
cd launch
touch sensor_robot_enable.launch
```

## (3) 编写launch文件如下
* sensor_robot_enable.launch
* 请注意，关于static_transform_publisher类型的静态tf转换不能改动，涉及到相机坐标系合并到机器人坐标的tf树
* 未来Kuavo的摄像头如果机械结构位置改变（包含位置的改变和姿态的改变），需要重新在solidwork当中对于real_camera_link的位置进行重新urdf导出，并且将其放置在 ar_control/model位置下
```xml
<!-- ar_track.launch -->
<launch>
    <!-- Launch realsense2_camera -->
    <include file="$(find realsense2_camera)/launch/rs_camera.launch" />

    <!-- 启动 apriltag_ros continuous_detection -->
    <include file="$(find apriltag_ros)/launch/continuous_detection.launch">
      <arg name="camera_name" value="/camera/color" />
      <arg name="image_topic" value="image_raw" />
    </include>

    <!-- 启动 robot_state_publisher 发布机器人的Link坐标和TF转换关系，里面请记住一定要包含相机real_camera_Link和base_link的 link关系和joint关系 -->
    <!-- Set the robot_description parameter to the path of the URDF file -->
    <param name="robot_description" textfile="$(find ar_control)/model/Kuavo_with_Camera/urdf/Kuavo_with_Camera.urdf"/>

    <!-- Start robot_state_publisher node -->
    <node name="robot_state_publisher" pkg="robot_state_publisher" type="robot_state_publisher" respawn="false" output="screen"/>

    <!-- real_camera_link坐标系对齐，您需要正确设置URDF文件中的joint元素。考虑到RealSense相机通常采用右手坐标系（X轴向右，Y轴向下，Z轴远离相机），
       而ROS中常用的机器人坐标系（X轴向前，Y轴向左，Z轴向上），需要通过旋转来对齐这两个坐标系。 -->
    <!-- 发布RealSense光学框架对于相机框架的静态坐标转换关系 -->
    <node pkg="tf2_ros" type="static_transform_publisher" name="camera_to_optical_frame" args="0 0 0 -1.5707 0 -1.5707 real_camera_link camera_color_optical_frame" />

    <node pkg="tf2_ros" type="static_transform_publisher" name="camera_to_real_frame" args="0 0 0 0 0 0 real_camera_link camera_link" />
  
    <!-- 启动 ARControlNode -->
    <node pkg="ar_control" type="ar_control_node.py" name="ar_control_node" output="screen" respawn="true" respawn_delay="5" />
</launch>
```