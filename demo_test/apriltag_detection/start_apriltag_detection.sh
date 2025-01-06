#!/bin/bash

# 设置ROS环境
source /opt/ros/noetic/setup.bash
source ~/kuavo_ros_application/devel/setup.bash

# 启动RealSense相机节点
echo "启动RealSense相机节点..."
roslaunch realsense2_camera rs_camera.launch &
REALSENSE_PID=$!

# 添加延时，确保相机节点完全启动
sleep 5

# 启动AprilTag检测节点
echo "启动AprilTag检测程序..."
roslaunch apriltag_ros continuous_detection.launch camera_name:=/camera/color image_topic:=image_raw &
APRILTAG_PID=$!

# 添加延时，确保AprilTag节点完全启动
sleep 3

# 启动RViz并加载当前目录下的 .rviz 配置文件
echo "启动RViz并加载配置文件..."
rosrun rviz rviz -d apriltag_detection.rviz & 
RVIZ_PID=$!

# 启动Python程序
echo "启动相对距离检测程序..."
python3 relative_distance.py &
PYTHON_PID=$!

# 等待用户中止
echo "按Ctrl+C停止..."

# 捕捉Ctrl+C终止信号，确保程序结束时清理所有进程
trap 'cleanup' SIGINT
cleanup() {
    echo "停止所有节点..."
    kill $PYTHON_PID 2>/dev/null
    kill $RVIZ_PID 2>/dev/null
    kill $APRILTAG_PID 2>/dev/null
    kill $REALSENSE_PID 2>/dev/null
    exit 0
}

# 使用单个wait来保持脚本运行
wait
