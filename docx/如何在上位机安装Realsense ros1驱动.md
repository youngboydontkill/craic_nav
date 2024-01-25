## 因为官网  [InterReal Sense 仓库](https://github.com/IntelRealSense/realsense-ros/tree/ros1-legacy)  明确表示后面主推ROS2, 对于ROS1版本不再进行维护
*所以对于该版本需要下载源码进行编译*
`选择ros1-legcy分支`

```bash
# 建立workspace（此步骤可跳过）
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src/
catkin_init_workspace 
cd ..
catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc

# （一） 在catkin_ws/src/下载源程序
cd src
git clone https://github.com/IntelRealSense/realsense-ros.git
git clone https://github.com/pal-robotics/ddynamic_reconfigure.git

# （二） catkin_make_isolated 编译 因为AprilTag的原始CMake库是非均质工作空间
cd ~/catkin_ws && catkin_make_isolated

# （三） source ros1工作空间下的功能包 引入到当前目录
source ~/ros_catkin_ws/install_isolated/local_setup.bash

# （四） 测试launch 
roslaunch realsense2_camera demo_pointcloud.launch # 测试点云数据
roslaunch realsense2_camera rs_camera.launch   # **启动所有相机功能**
roslaunch realsense2_camera rs_rgbd.launch  #  **仅启动彩色和深度相机**
roslaunch realsense2_camera rs_color.launch # **启动只有彩色相机**
 

# （五） 在打开的rviz里面查看其他图像数据是否正常

# 其他测试
## 查看发布的topic
rostopic list

## 查看相机内参
# 方法一
rostopic echo /camera/color/camera_info 
rostopic echo /camera/aligned_depth_to_color/camera_info
```
