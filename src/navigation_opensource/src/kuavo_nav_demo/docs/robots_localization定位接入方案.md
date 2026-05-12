# robots_localization 定位接入 kuavo_nav_demo 解决方案

## 问题分析

### robots_localization (rm_sentry_localization) 的输出

**发布的话题**：
- `/odometry` - frame_id: `camera_init`, child_frame_id: `body`
- `/odometry_imu` - frame_id: `camera_init`, child_frame_id: `body`

**发布的TF**：
- `camera_init` -> `body` (动态)

**坐标系定义**：
- `camera_init` - 世界坐标系 (地图坐标系)
- `body` - 机器人坐标系 (IMU坐标系)

### move_base 的期望

**期望的TF链**：
```
map -> odom -> base_link
```

**期望的话题**：
- `/odom` - 里程计话题 (frame_id: `odom`, child_frame_id: `base_link`)

## 解决方案

### 核心思路

1. 将 `camera_init` 视为 `map` (世界坐标系)
2. 将 `body` 视为 `base_link` (机器人坐标系)
3. 通过静态TF建立坐标系映射
4. 通过话题重映射适配move_base

### 完整的TF链

```
map (静态) -> camera_init (静态，identity)
camera_init -> body (动态，由robots_localization发布)
body -> base_link (静态，identity)
```

等效于：
```
map -> base_link (动态，包含完整的位姿信息)
```

### 话题映射

| robots_localization发布 | move_base期望 | 映射方式 |
|------------------------|--------------|----------|
| `/odometry_imu` | `/odom` | launch中remap |
| `/odometry_imu` (child_frame_id: `body`) | `/odom` (child_frame_id: `base_link`) | TF: body->base_link |

## 配置文件

### 1. Launch文件: `kuavo_nav_test_rm_sentry.launch`

```xml
<launch>
    <!-- 1. 启动 robots_localization -->
    <include file="$(find robots_localization)/launch/localization_craic_sim.launch" />

    <!-- 2. 发布静态TF -->
    <node pkg="tf2_ros" type="static_transform_publisher" name="tf_map_camera_init"
          args="0 0 0 0 0 0 map camera_init" />
    <node pkg="tf2_ros" type="static_transform_publisher" name="tf_body_base_link"
          args="0 0 0 0 0 0 body base_link" />

    <!-- 3. 加载2D地图 -->
    <node name="map_server" pkg="map_server" type="map_server" args="$(arg 2dmap)" />

    <!-- 4. 点云转激光扫描 -->
    <include file="$(find kuavo_nav_demo)/launch/pointcloud_to_laserscan.launch" />

    <!-- 5. 启动move_base (包含重映射) -->
    <include file="$(find kuavo_nav_demo)/launch/kuavo_movebase_sim.launch">
        <remap from="/odom" to="/odometry_imu" />
    </include>
</launch>
```

### 2. Costmap配置: `local_costmap_params.yaml`

```yaml
local_costmap:
  global_frame: camera_init  # 使用camera_init作为局部地图坐标系
  robot_base_frame: base_link
  ...
```

### 3. DWA配置: `base_local_planner_params.yaml`

```yaml
DWAPlannerROS:
  odom_topic: odom  # 通过launch文件重映射为 /odometry_imu
  ...
```

## 使用步骤

### 1. 编译

```bash
cd /root/nav_ws
source /opt/ros/noetic/setup.bash
catkin build kuavo_nav_demo robots_localization
source devel/setup.bash
```

### 2. 启动CRAIC仿真

确保CRAIC仿真环境已启动并发布：
- `/lidar/points` - LiDAR点云
- `/sensors_data_raw` - 传感器数据

### 3. 启动导航

```bash
# 仅启动导航
roslaunch kuavo_nav_demo kuavo_nav_test_rm_sentry.launch

# 启动导航并显示RViz
roslaunch kuavo_nav_demo kuavo_nav_test_rm_sentry.launch rviz:=true
```

### 4. 发送导航目标

在RViz中：
1. 点击 "2D Pose Estimate" 设置初始位姿
2. 点击 "Nav Goal" 设置目标点

或使用命令行：
```bash
rostopic pub /move_base_simple/goal geometry_msgs/PoseStamped \
  "header: {frame_id: 'map'}
   pose: {position: {x: 1.0, y: 1.0, z: 0.0},
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}"
```

### 5. 验证

```bash
# 检查TF树
rosrun tf view_frames

# 检查odometry
rostopic echo /odom

# 检查TF变换
rosrun tf tf_echo map base_link

# 检查速度命令
rostopic echo /cmd_vel
```

## 数据流

```
CRAIC仿真
  ├── /lidar/points (传感器输入)
  └── /sensors_data_raw (IMU输入)
              ↓
   robots_localization
  ├── /odometry_imu (定位结果)
  └── TF: camera_init -> body
              ↓
   TF转换层
  ├── map -> camera_init (静态)
  └── body -> base_link (静态)
              ↓
   move_base导航
  ├── 输入: /odometry, /scan, /map
  └── 输出: /cmd_vel (控制命令)
              ↓
   CRAIC仿真机器人
```

## 常见问题

### 1. TF树断裂

**现象**: `Could not find a connection between 'map' and 'base_link'`

**解决**:
- 确认robots_localization已启动
- 检查静态TF是否发布: `rostopic echo /tf_static`
- 等待robots_localization初始化完成

### 2. Odometry缺失

**现象**: move_base无法接收odometry

**解决**:
- 检查话题重映射: `rostopic echo /odom`
- 确认robots_localization发布: `rostopic echo /odometry_imu`

### 3. 速度命令无响应

**现象**: 机器人不响应 `/cmd_vel`

**解决**:
- 检查CRAIC仿真是否订阅 `/cmd_vel`: `rostopic info /cmd_vel`
- 检查速度命令是否发布: `rostopic echo /cmd_vel`

### 4. 定位漂移

**现象**: 定位结果不准确

**解决**:
- 调整 `robots_localization/config/craic_sim.yaml` 中的参数
- 检查LiDAR外参配置
- 检查IMU数据质量

## 文件清单

| 文件 | 路径 | 说明 |
|------|------|------|
| 主launch文件 | `kuavo_nav_demo/launch/kuavo_nav_test_rm_sentry.launch` | 导航入口 |
| 点云转激光 | `kuavo_nav_demo/launch/pointcloud_to_laserscan.launch` | 激光扫描转换 |
| 局部costmap | `kuavo_nav_demo/param/sim_param/local_costmap_params.yaml` | 局部地图配置 |
| DWA配置 | `kuavo_nav_demo/param/sim_param/base_local_planner_params.yaml` | 路径规划配置 |
| 定位launch | `robots_localization/launch/localization_craic_sim.launch` | 定位入口 |
| 定位配置 | `robots_localization/config/craic_sim.yaml` | 定位参数 |
| PCD地图 | `robots_localization/map/sim_r.pcd` | 3D点云地图 |
| 2D地图 | `kuavo_nav_demo/maps/sim_r.yaml` | 2D栅格地图 |