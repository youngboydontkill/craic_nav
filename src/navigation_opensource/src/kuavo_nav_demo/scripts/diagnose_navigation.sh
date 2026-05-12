#!/bin/bash
# 导航调试诊断脚本

echo "======================================"
echo "TF树诊断"
echo "======================================"

# 等待TF稳定
sleep 2

# 检查TF树
echo "检查TF树结构..."
timeout 5 rosrun tf view_frames 2>/dev/null || echo "TF树生成失败"

echo ""
echo "检查关键TF变换..."
timeout 5 rosrun tf tf_echo map base_link 2>&1 || echo "map -> base_link TF不可用"

echo ""
echo "检查所有静态TF..."
timeout 5 rostopic echo /tf_static -n 1 2>&1 || echo "静态TF不可用"

echo ""
echo "======================================"
echo "话题诊断"
echo "======================================"

# 检查odometry
echo "检查 /odometry_imu..."
timeout 5 rostopic echo /odometry_imu -n 1 2>&1 || echo "/odometry_imu 不可用"

echo ""
echo "检查 /odom (重映射后)..."
timeout 5 rostopic echo /odom -n 1 2>&1 || echo "/odom 不可用"

echo ""
echo "检查 /scan..."
timeout 5 rostopic echo /scan -n 1 2>&1 || echo "/scan 不可用"

echo ""
echo "检查 /cloud_registered_world_dense..."
timeout 5 rostopic echo /cloud_registered_world_dense -n 1 2>&1 || echo "/cloud_registered_world_dense 不可用"

echo ""
echo "检查 /cmd_vel..."
rostopic info /cmd_vel 2>&1 || echo "/cmd_vel 不存在"

echo ""
echo "======================================"
echo "话题发布者/订阅者诊断"
echo "======================================"

echo "所有活跃话题:"
timeout 3 rostopic list 2>&1 | head -30

echo ""
echo "======================================"
echo "节点诊断"
echo "======================================"

echo "运行中的节点:"
timeout 3 rosnode list 2>&1 | head -20

echo ""
echo "move_base节点状态:"
rosnode info /move_base 2>&1 | grep -A 5 "Subscriptions\|Publications" || echo "move_base未运行"

echo ""
echo "robots_localization节点状态:"
rosnode info /robots_localization 2>&1 | grep -A 5 "Subscriptions\|Publications" || echo "robots_localization未运行"

echo ""
echo "======================================"
echo "Costmap诊断"
echo "======================================"

echo "检查全局costmap..."
timeout 3 rostopic echo /move_base/global_costmap/footprint 2>&1 | head -5 || echo "全局costmap不可用"

echo ""
echo "检查局部costmap..."
timeout 3 rostopic echo /move_base/local_costmap/footprint 2>&1 | head -5 || echo "局部costmap不可用"

echo ""
echo "======================================"
echo "诊断完成"
echo "======================================"