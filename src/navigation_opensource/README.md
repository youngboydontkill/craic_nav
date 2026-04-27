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

KUAVO不同机型对应不同的MID360安装方向，驱动层会根据 `robot_version` 自动选择配置文件：

- kuavo4：`robot_version=45` 或 `49`
- kuavo5：`robot_version=52`

- `robot_version=45` 或 `49`
  使用 [MID360_config.json](src/livox_ros_driver2/config/MID360_config.json)，对应“反装”版本。
- `robot_version=52`
  使用 [MID360_config_52.json](src/livox_ros_driver2/config/MID360_config_52.json)，对应“反装并且前后旋转180度”的版本。

当前约定的驱动外参为：

- `45/49`: `roll=180, pitch=0, yaw=0`
- `52`: `roll=180, pitch=0, yaw=180`

默认参数是 `robot_version=45`（兼容45/49），所以 kuavo4 常规可以不传；kuavo5 需要显式传 `robot_version:=52`。例如：

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch
roslaunch kuavo_nav_demo kuavo_nav_test.launch robot_version:=52
```

### 建图

实物建图主入口：

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch
```
kuavo5请改为：`roslaunch kuavo_nav_demo kuavo_build_map.launch robot_version:=52`

#### 建图模式说明

当前版本仅保留纯雷达建图链路。

```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch
```

特点：

- 不依赖整机 `base_link` TF
- 保留纯雷达链路，适合只有雷达定位链路时使用
- `Pointcloud2Map.launch` 中默认不启用 `filter_ground`
- 地面和障碍物主要通过固定高度窗区分：
  - `pointcloud_min_z_hang=-0.5`
  - `pointcloud_max_z_hang=0.0`
- 当前 `kuavo_build_map.launch` 参数以 launch 文件中已声明项为准

#### 建图相关说明

- 2D投影建图节点使用的是 [Pointcloud2Map.launch](src/FAST_LIO/launch/Pointcloud2Map.launch)
- 点云输入默认来自 `/cloud_registered_body`
- 固定帧默认是 `robot_foot_init`
- launch 中会补充静态 TF：`body -> livox_frame`、`camera_init -> robot_foot_init`、`robot_foot_init -> odom`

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

保存后的地图可以继续手动修正。仓库自带 `ros_map_editor`（`MapEditor.py`）的实际使用方式如下。

1. 准备同名地图文件对：`xxx.pgm` 与 `xxx.yaml` 必须在同一目录下。
1. 建议先备份原图，`Save` 会直接覆盖原始 `.pgm` 文件。
1. 若依赖缺失，请先安装：`python3-pyqt5`、`python3-pil`、`python3-yaml`。
1. 启动编辑器（文件名可带或不带 `.pgm` 后缀）：

```bash
cd src/navigation_opensource/src/ros_map_editor
python3 MapEditor.py /absolute/path/to/your_map.pgm
# 或
python3 MapEditor.py /absolute/path/to/your_map
```

1. 界面操作：`Color=alternate` 时，左键单击按 `白 -> 黑 -> 灰 -> 白` 循环切换单元格。
1. 界面操作：`Color=occupied` 时，左键拖动涂黑（占据，像素值 0）。
1. 界面操作：`Color=unoccupied` 时，左键拖动涂白（空闲，像素值 255）。
1. 界面操作：`Color=uncertain` 时，左键拖动涂灰（未知，像素值 200）。
1. 界面操作：`Zoom` 可调整显示倍率（100% 到 1600%）。
1. 界面操作：点击 `Save` 会保存到当前打开的 `.pgm` 文件；对应 `.yaml` 内容不会被修改。
1. 常见报错：`Cannot open file ...`，通常是输入路径不对或文件不存在。
1. 常见报错：`This is not a PGM formatted file.`，通常是输入不是可识别的 PGM 灰度地图。
1. 常见报错：`Corresponding YAML file ... is missing or incorrectly formatted.`，通常是缺少同名 `.yaml` 或 YAML 格式错误。

### 定位与导航

实物导航推荐入口：

```bash
roslaunch kuavo_nav_demo kuavo_nav_test.launch
```
kuavo5请改为：`roslaunch kuavo_nav_demo kuavo_nav_test.launch robot_version:=52`

该入口会自动启动：

- Livox MID360 驱动
- 基于 FAST-LIO 的定位模块
- `move_base` 导航
- `velocity_smoother_ema`

#### 导航模式说明

当前版本仅保留纯雷达导航链路：

```bash
roslaunch kuavo_nav_demo kuavo_nav_test.launch
```

特点：

- 不依赖 `base_link`
- 默认以 `body` 作为机器人本体参考
- 适合只有雷达定位链路时使用
- 当前 `kuavo_nav_test.launch` 参数以 launch 文件中已声明项为准

#### 导航说明

- `move_base` 入口是 [kuavo_movebase.launch](src/kuavo_nav_demo/launch/kuavo_movebase.launch)
- 默认会加载 `kuavo_nav_demo/param` 下的 costmap、局部规划器、全局规划器和运动约束参数
- 规划器订阅的里程计话题是 `Odometry`
- 当前实物配置下，局部导航主要围绕 `camera_init / robot_foot_init` 这套参考系工作，而不是传统 AMCL 的 `map -> odom -> base_link`

#### 注意事项

- kuavo4 默认可不传 `robot_version`；kuavo5 需要显式传 `robot_version:=52`
- 当前仓库导航入口参数以现有 launch 与配置文件为准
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
