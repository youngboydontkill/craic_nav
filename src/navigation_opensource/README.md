# Navigation OpenSource

一个基于ROS的综合导航系统，集成了多种用于基于LiDAR的SLAM、定位和自主导航的工作空间。
> 对于动态环境的建图，还有待改进，本文也提供了修图软件或者工具对栅格地图进行编辑，去除动态障碍物以后，可以实现调用move_base完成导航工作。

## 概述

本仓库包含了构建完整移动机器人导航栈的开源软件包集合。它包括：

- Livox LiDAR的驱动程序
- 快速LiDAR-惯性里程计(FAST-LIO)用于状态估计
- 在预构建地图中进行全局定位的模块
- 点云处理工具
- ROS导航栈集成

## 核心组件

### LiDAR驱动
- **livox_ros_driver2**: Livox LiDAR传感器的ROS驱动
- **livox2pointcloud**: 将Livox自定义消息转换为标准PointCloud2的工具

### SLAM和里程计
- **FAST_LIO**: 快速LiDAR-惯性里程计，用于精确的状态估计
- **FAST_LIO_LOCALIZATION**: 基于FAST-LIO的全局定位框架

### 点云处理
- **pointcloud_to_laserscan**: 将3D点云转换为2D激光扫描
- **pcd2pgm_package**: 将点云数据(PCD)转换为占用栅格地图(PGM)
- **octomap_mapping**: 使用八叉树进行3D占用地图构建
- **octomap_ros**: octomap库的ROS接口
- **octomap_msgs**: octomap的消息定义

### 导航
- **navigation**: ROS导航栈，包含规划器、代价地图和AMCL
- **velocity_smoother_ema**: 使用指数移动平均法平滑速度命令
- **ros_map_editor**: ROS地图文件编辑工具
- **kuavo_nav_demo**: 展示导航功能的演示包

## 安装

### 前提条件
- Ubuntu 18.04或更高版本
- ROS Melodic或更新版本
- PCL 1.8或更高版本
- Eigen 3.3.4或更高版本

### 构建指南

1. 克隆仓库：
```bash
git clone https://www.lejuhub.com/kuavo_research_editiion/navigation_opensource.git
```

2. 构建工作空间：
```bash
cd ~/navigation_opensource
catkin build
source devel/setup.bash
```

## 使用方法

### 版本与安装方向说明

MID360目前区分两类安装方式，驱动层会根据 `robot_version` 自动选择配置文件：

- `robot_version=45` 或 `49`
  使用 [MID360_config.json](src/livox_ros_driver2/config/MID360_config.json)，对应“反装”版本。
- `robot_version=52`
  使用 [MID360_config_52.json](src/livox_ros_driver2/config/MID360_config_52.json)，对应“反装并且前后旋转180度”的版本。

当前约定的驱动外参为：

- `45/49`: `roll=180, pitch=0, yaw=0`
- `52`: `roll=180, pitch=0, yaw=180`

推荐在所有实物启动命令里都显式传入 `robot_version`，例如：

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch robot_version:=45
roslaunch kuavo_nav_demo kuavo_nav_test.launch robot_version:=52
```

### 建图

实物建图主入口：

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch robot_version:=45
```

#### 建图两种模式

1. 未站立 / 纯雷达建图

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch robot_version:=45
```

特点：

- 不依赖整机 `base_link` TF
- 保留纯雷达链路，适合机器人未站立、只有雷达自身定位时使用
- `Pointcloud2Map.launch` 中默认不启用 `filter_ground`
- 地面和障碍物主要通过固定高度窗区分：
  - `pointcloud_min_z_hang=-0.5`
  - `pointcloud_max_z_hang=0.0`

2. 站立后建图

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch stand:=true robot_version:=52
```

如果站立模式下稳定机身坐标系不是 `base_link`，可以显式指定：

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch stand:=true robot_version:=52 mapping_base_frame:=body
```

特点：

- 假设机器人自身已经发布真实的整机 TF
- `Pointcloud2Map.launch` 中启用 `filter_ground`
- 使用稳定机身系做地面平面分割，默认：
  - `base_frame_id_stand=base_link`
  - `ground_filter_distance_stand=0.12`
  - `ground_filter_plane_distance_stand=0.20`
  - `ground_filter_angle_stand=0.15`
- 同时放宽点云高度窗，主要依赖平面分割而不是死阈值：
  - `pointcloud_min_z_stand=-1.0`
  - `pointcloud_max_z_stand=1.5`

#### 建图相关说明

- 2D投影建图节点使用的是 [Pointcloud2Map.launch](src/FAST_LIO/launch/Pointcloud2Map.launch)
- 点云输入默认来自 `/cloud_registered_body`
- 固定帧默认是 `robot_foot_init`
- 站立模式下，`base_link -> radar` 由机器人自身 TF 提供；launch 中只补 `radar -> livox_frame` 的兼容关系

#### 地图保存

建图完成后，可以将 ROS 中的地图话题保存为标准 `.pgm` 和 `.yaml` 文件：

```bash
roslaunch kuavo_nav_demo save_pgm_map_auto_fix.launch map_path:=/your/save/path file_name:=your_map_name
```

常用参数：

- `map_path`：保存目录，默认是 `kuavo_nav_demo/maps`
- `file_name`：保存文件名，不带扩展名

该 launch 会自动：

- 调用 `map_server/map_saver` 保存地图
- 监控并修正 YAML 中可能出现的 `nan`
- 避免 `origin: [x, y, nan]` 导致 `map_server` 读取失败

也可以单独运行监控器：

```bash
roslaunch kuavo_nav_demo map_yaml_monitor.launch monitor_dir:=/your/maps/directory
```

#### 地图编辑

保存后的地图可以继续手动修正：

1. 使用 `kolourpaint` 等图片工具直接编辑 `.pgm`
2. 使用仓库自带的 `ros_map_editor`

```bash
python3 MapEditor.py test_map.pgm
```

### 定位与导航

实物导航推荐入口：

```bash
roslaunch kuavo_nav_demo kuavo_nav_test.launch robot_version:=45
```

该入口会自动启动：

- Livox MID360 驱动
- 基于 FAST-LIO 的定位模块
- `move_base` 导航
- `velocity_smoother_ema`

#### 导航两种模式

1. 纯雷达导航

```bash
roslaunch kuavo_nav_demo kuavo_nav_test.launch robot_version:=45
```

特点：

- 不依赖 `base_link`
- 默认以 `body` 作为机器人本体参考
- 适合机器人未站立、只有雷达定位链路时使用

2. 站立后绑定机身导航

```bash
roslaunch kuavo_nav_demo kuavo_nav_test.launch stand:=true bind_base_link:=true robot_version:=52
```

特点：

- 只有在 `stand:=true` 时，`bind_base_link:=true` 才有意义
- 此时导航会把 `robot_base_frame` 切到 `base_link`
- 要求机器人自身已经发布有效的整机 TF，否则导航坐标链会断开

#### 导航说明

- `move_base` 入口是 [kuavo_movebase.launch](src/kuavo_nav_demo/launch/kuavo_movebase.launch)
- 默认会加载 `kuavo_nav_demo/param` 下的 costmap、局部规划器、全局规划器和运动约束参数
- 规划器订阅的里程计话题是 `Odometry`
- 当前实物配置下，局部导航主要围绕 `camera_init / robot_foot_init` 这套参考系工作，而不是传统 AMCL 的 `map -> odom -> base_link`

#### 注意事项

- 建议在实物上始终显式传 `robot_version`
- `stand:=true` 模式下，请先确认机器人已经开始发布真实的站立 TF
- 地图应尽量在静态环境下采集；动态障碍物建议在保存后进一步修图
- 如果局部障碍层仍把地面当作障碍，下一步建议继续区分 `PointsCloud2toLaserscan.launch` 中的 `min_height/max_height`
## To Do
- 优化局部路径规划效果
- 尝试不同的建图（或者优化效果）
- 优化代码架构
- 多做测试

## 致谢

本仓库集成了来自各种开源项目的工作：
- [FAST-LIO](https://github.com/hku-mars/FAST_LIO)
- [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)
- [Livox ROS Driver](https://github.com/Livox-SDK/livox_ros_driver)
- [ROS Navigation Stack](https://github.com/ros-planning/navigation)
- [OctoMap](https://github.com/OctoMap/octomap) 
