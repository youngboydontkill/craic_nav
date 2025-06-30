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

- 建图
```
# 推荐建图流程（以Livox激光雷达为例，支持地面滤波与动态点剔除）
# 1. 启动地面滤波与建图launch文件
roslaunch kuavo_nav_demo kuavo_mapping_with_ground_filter.launch

# 2. 采集点云数据，系统会自动完成地面点滤除、动态点剔除、地图构建等

# 3. 建图完成后，可在fast_lio/PCD/scans.pcd等路径下获得点云地图
```

### kuavo_mapping_with_ground_filter.launch 主要功能说明
- 启动Livox驱动与点云转换（livox_ros_driver2 + livox2pointcloud）
- 角度/高度/距离等多重点云滤波（angle_filter节点）
- FAST_LIO实时建图（fastlio_mapping节点）
- 增强地面邻近滤除（enhanced_ground_proximity_filter节点），可有效去除地面点和部分动态点
- Octomap三维栅格地图构建（octomap_server节点，输入为地面点）
- 可选RViz/foxglove可视化

### 主要参数说明（可在launch文件中调整）
- 点云滤波相关：min_angle_deg/max_angle_deg、min_height/max_height、min_distance/max_distance等
- 地面滤波相关：distance_threshold、normal_distance_weight、use_voxel_filter、voxel_size等
- 动态点剔除相关：resolution、dynamic_threshold、use_clustering等
- Octomap相关：resolution、pointcloud_max_z/pointcloud_min_z等

### 典型应用场景
- 针对有地面、动态障碍物的室内外环境，自动完成地面点和动态点的滤除，获得高质量静态地图
- 地图可用于后续AMCL定位、move_base导航等任务

### 注意事项
- 建图完成后可用地图编辑工具进一步修正栅格地图，去除残留动态障碍物。

推荐两种地图修正方式：
1. 使用kolourpaint等图片编辑软件，直接对.pgm地图文件进行像素级编辑，适合简单的障碍物擦除、区域填充等操作。
2. 使用本仓库自带的ros_map_editor工具，支持更专业的地图可视化编辑：
   - 进入ros_map_editor目录，运行：
     ```bash
     python3 MapEditor.py test_map.pgm
     ```
   - 支持加载.pgm地图文件，鼠标涂抹、橡皮擦、区域填充、保存等功能

### 地图保存

建图或地图修正完成后，可以使用如下方法将ROS中的地图话题保存为标准的.pgm和.yaml格式：

1. 推荐使用本仓库自带的自动修正launch文件进行保存：

   ```bash
   roslaunch kuavo_nav_demo save_pgm_map_auto_fix.launch map_path:=/your/save/path file_name:=your_map_name
   ```

   - `map_path`：保存地图的文件夹路径（默认为`kuavo_nav_demo/maps`）
   - `file_name`：保存的地图文件名（不带扩展名）
   - `map_topic`：地图话题名称（默认为`/projected_map`）

2. 该launch文件会自动完成以下操作：
   - 启动地图YAML监控器，持续监控地图文件变化
   - 调用`map_server`包的`map_saver`节点保存地图
   - 自动检测并修正YAML文件中的NaN值问题
   - 显示处理结果

3. 也可以单独启动地图监控器，持续监控并修正指定目录中的地图文件：

   ```bash
   roslaunch kuavo_nav_demo map_yaml_monitor.launch monitor_dir:=/your/maps/directory
   ```

4. 这种方式解决了地图保存时`origin: [x, y, nan]`导致`map_server`读取报错的问题，无需手动修改。

### 地图编辑

保存后的地图如需进一步修正，可使用以下工具：

1. 使用kolourpaint等图片编辑软件，直接对.pgm地图文件进行像素级编辑，适合简单的障碍物擦除、区域填充等操作。
2. 使用本仓库自带的ros_map_editor工具，支持更专业的地图可视化编辑：
   - 进入ros_map_editor目录，运行：
     ```bash
     python3 MapEditor.py test_map.pgm
     ```
   - 支持加载.pgm地图文件，鼠标涂抹、橡皮擦、区域填充、保存等功能

## 导航与自动路径规划

完成建图、地图保存与修正后，可使用本仓库的导航功能实现自主路径规划与移动。

#### 推荐导航启动流程

1. 启动一键导航launch文件：

   ```bash
   roslaunch kuavo_nav_demo kuavo_test.launch
   ```

   该launch文件会自动完成以下操作：
   - 启动Livox激光雷达驱动（livox_ros_driver2）
   - 启动定位模块（fast_lio_localization/kuavo_localize.launch），实现基于点云地图的AMCL定位
   - 启动move_base导航（kuavo_movebase.launch），加载多种costmap和规划器参数
   - 自动发布初始位姿（publish_initial_pose.py），可根据实际情况修改初始位姿参数

2. 也可单独启动move_base导航：

   ```bash
   roslaunch kuavo_nav_demo kuavo_movebase.launch
   ```

   - move_base节点会加载kuavo_nav_demo/param目录下的各种参数文件，包括全局/局部代价地图、局部/全局规划器、运动约束等
   - 默认订阅/map（可通过args重映射为prior_map）、/Odometry等话题
   - 支持velocity_smoother_ema进行速度平滑处理

#### 典型应用说明
- 启动导航后，可在RViz中设置目标点，机器人将自动规划路径并避障前往目标
- 支持多种地图来源（如prior_map），可根据实际需求调整
- 参数可在param目录下灵活配置，适应不同机器人和场景

#### 注意事项
- 初始位姿建议根据实际环境设置，确保定位收敛
- 地图需为静态高质量地图，动态障碍物建议提前修正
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