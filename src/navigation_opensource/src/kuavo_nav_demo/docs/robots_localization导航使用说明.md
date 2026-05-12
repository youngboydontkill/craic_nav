# 使用 robots_localization 进行CRAIC仿真导航

## 概述

本文档说明如何使用 `robots_localization` (rm_sentry_localization_2025) 包替代 FAST_LIO_LOCALIZATION 进行CRAIC仿真环境中的定位和导航。

## 前置条件

1. 确保 `robots_localization` 包已正确编译
2. 确保 PCD 地图文件位于 `robots_localization/map/sim_r.pcd`
3. 确保 2D 地图文件位于 `kuavo_nav_demo/maps/sim_r.yaml`
4. CRAIC仿真环境已启动并发布以下topic：
   - `/lidar/points` - LiDAR点云数据
   - `/sensors_data_raw` - 传感器原始数据（包含IMU）

## 架构说明

### TF坐标转换链

```
robots_localization 发布: camera_init -> body
                                    ↓
tf_odom_republisher 重发布为: map -> base_link
                                    ↓
move_base 使用: map -> odom -> base_link
```

### 主要组件

1. **robots_localization**: 基于FAST-LIO2的定位模块
   - 输入: `/lidar/points` (点云), `/imu_transformed` (IMU)
   - 输出: `/odometry` (camera_init -> body), TF (camera_init -> body)

2. **sim_imu_bridge**: IMU数据转换节点
   - 输入: `/sensors_data_raw` (kuavo_msgs/sensorsData)
   - 输出: `/imu_transformed` (sensor_msgs/Imu)

3. **tf_odom_republisher**: TF和Odometry重发布节点
   - 将 camera_init -> body 重发布为 map -> base_link
   - 将 /odometry 重发布为 /Odometry

4. **pointcloud_to_laserscan**: 点云转激光扫描
   - 输入: `/lidar/points`
   - 输出: `/scan`

5. **move_base**: 导航规划器
   - 输入: `/Odometry`, `/scan`, `/map`
   - 输出: `/cmd_vel`

## 启动方式

### 方式1: 直接启动完整导航

```bash
cd /root/nav_ws
source devel/setup.bash

# 启动导航 (不显示RViz)
roslaunch kuavo_nav_demo kuavo_nav_test_rm_sentry.launch

# 启动导航 (显示RViz)
roslaunch kuavo_nav_demo kuavo_nav_test_rm_sentry.launch rviz:=true
```

### 方式2: 分步启动

#### 1. 启动定位模块

```bash
roslaunch robots_localization localization_craic_sim.launch
```

#### 2. 启动TF重发布

```bash
rosrun kuavo_nav_demo tf_odom_republisher.py
```

#### 3. 启动move_base

```bash
roslaunch kuavo_nav_demo kuavo_movebase_sim.launch
```

## 参数配置

### robots_localization 配置

配置文件: `navigation_opensource/src/robots_localization/config/craic_sim.yaml`

关键参数:
```yaml
common:
    lid_topic: "/lidar/points"
    imu_topic: "/imu_transformed"

mapping:
    mapping_en: false  # 定位模式
    extrinsic_T: [-0.003, 0.0, 0.542601]  # LiDAR -> IMU外参
    extrinsic_R: [...]  # 旋转矩阵
```

### move_base 配置

配置文件: `navigation_opensource/src/kuavo_nav_demo/param/sim_param/`

主要配置:
- `costmap_common_params.yaml` - 代价地图通用参数
- `local_costmap_params.yaml` - 局部代价地图参数
- `global_costmap_params.yaml` - 全局代价地图参数
- `base_local_planner_params.yaml` - 局部规划器参数
- `global_planner_params.yaml` - 全局规划器参数

## 测试导航

使用RViz发送目标点:
1. 启动RViz: `roslaunch kuavo_nav_demo kuavo_nav_test_rm_sentry.launch rviz:=true`
2. 点击 "2D Pose Estimate" 设置初始位姿
3. 点击 "Nav Goal" 设置目标点

或使用命令行发送目标:
```bash
rostopic pub /move_base_simple/goal geometry_msgs/PoseStamped \
  "header:
    frame_id: 'map'
  pose:
    position:
      x: 1.0
      y: 1.0
      z: 0.0
    orientation:
      x: 0.0
      y: 0.0
      z: 0.0
      w: 1.0"
```

## 常见问题

### 1. TF变换失败

**问题**: `TF lookup failed` 错误

**解决**:
- 确认 `robots_localization` 已启动并发布TF
- 使用 `rosrun tf view_frames` 检查TF树
- 使用 `rostopic echo /tf` 查看TF发布情况

### 2. Odometry缺失

**问题**: move_base无法接收odometry

**解决**:
- 确认 `tf_odom_republisher` 已启动
- 检查 `/Odometry` topic是否有数据: `rostopic echo /Odometry`
- 检查TF链是否完整: `rosrun tf tf_echo map base_link`

### 3. 激光扫描数据缺失

**问题**: 局部代价地图无障碍物信息

**解决**:
- 确认 `pointcloud_to_laserscan` 已启动
- 检查 `/scan` topic是否有数据: `rostopic echo /scan`
- 检查点云topic: `rostopic echo /lidar/points`

### 4. 地图加载失败

**问题**: map_server无法加载地图

**解决**:
- 确认地图文件路径正确
- 检查YAML文件格式
- 使用 `rosrun map_server map_saver` 验证地图文件

## 文件结构

```
nav_ws/
├── src/
│   ├── navigation_opensource/
│   │   ├── src/
│   │   │   ├── robots_localization/
│   │   │   │   ├── launch/
│   │   │   │   │   └── localization_craic_sim.launch
│   │   │   │   ├── config/
│   │   │   │   │   └── craic_sim.yaml
│   │   │   │   └── map/
│   │   │   │       └── sim_r.pcd
│   │   │   └── kuavo_nav_demo/
│   │   │       ├── launch/
│   │   │       │   ├── kuavo_nav_test_rm_sentry.launch
│   │   │       │   ├── kuavo_movebase_sim.launch
│   │   │       │   └── pointcloud_to_laserscan.launch
│   │   │       ├── scripts/
│   │   │       │   └── tf_odom_republisher.py
│   │   │       └── maps/
│   │   │           └── sim_r.yaml
```

## 参考文档

- robots_localization README: `navigation_opensource/src/robots_localization/README.md`
- kuavo_nav_demo文档: `navigation_opensource/src/kuavo_nav_demo/README.md`
- CRAIC仿真文档: `leju_kuavo_craic_2026/README.md`