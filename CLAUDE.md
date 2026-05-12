# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is the **Kuavo Navigation Workspace** - a ROS Noetic workspace for Kuavo humanoid robot navigation, SLAM, and general functionality.

**Primary Uses:**
- LiDAR-based SLAM and localization
- Navigation with move_base
- Camera and vision processing
- Audio processing
- Motion planning with MoveIt
- Robot control and monitoring

## Build System

This is a ROS catkin workspace. Use `catkin build` for building:

```bash
cd /root/nav_ws
source /opt/ros/noetic/setup.bash
catkin build
source devel/setup.bash
```

To exclude specific packages from building, create an empty `CATKIN_IGNORE` file in that package directory.

## Core Architecture

### Navigation & SLAM (`navigation_opensource/`)

**Key Components:**
- **FAST_LIO**: Fast LiDAR-Inertial Odometry for SLAM
- **FAST_LIO_LOCALIZATION**: Global localization module
- **livox_ros_driver2**: Livox MID360 LiDAR driver
- **livox2pointcloud**: Convert Livox messages to PointCloud2
- **navigation**: ROS navigation stack (move_base, AMCL, costmaps)
- **pcd2pgm_package**: Convert point cloud (PCD) to occupancy grid (PGM)
- **velocity_smoother_ema**: Velocity command smoothing
- **kuavo_nav_demo**: Navigation demos

**Launch Commands:**

```bash
# Build map (SLAM)
roslaunch kuavo_nav_demo kuavo_build_map.launch

# Navigate with existing map
roslaunch kuavo_nav_demo kuavo_nav_test.launch

# Kuavo5 requires robot_version parameter
roslaunch kuavo_nav_demo kuavo_nav_test.launch robot_version:=52
```

**Map Saving:**

```bash
# Auto-save with YAML fix
roslaunch kuavo_nav_demo save_pgm_map_auto_fix.launch map_path:=/root/nav_ws/pgm_output file_name:=sim_r

# Manual save
rosrun map_server map_saver -f /root/nav_ws/pgm_output/sim_r
```

**Map Editing:**

```bash
cd /root/nav_ws/src/navigation_opensource/src/ros_map_editor
python3 MapEditor.py /absolute/path/to/your_map.pgm
```

### Camera & Vision (`kuavo_camera/`, `ros_sensor_integration/`, `ros_vision/`)

**Key Components:**
- **kuavo_camera**: Main camera control with `cameras.launch`
- **ros_realsense**: RealSense camera driver
- **OrbbecSDK_ROS1**: Orbbec camera driver
- **detection_apriltag**: AprilTag detection and coordinate transformation
- **detection_yolo**: YOLOv5 object detection with point cloud segmentation

**Launch Commands:**

```bash
# Start all cameras
roslaunch kuavo_camera cameras.launch

# Continuous detection
roslaunch kuavo_camera continuous_detection.launch

# RealSense camera
roslaunch kuavo_camera realsense_camera.launch
```

**Parameters:** `has_head`, `has_left_wrist`, `has_right_wrist`, `rviz`

### Audio Processing (`ros_audio/`)

**Key Components:**
- **kuavo_audio_player**: Audio playback
- **kuavo_audio_recorder**: Audio recording
- **kuavo_audio_receiver**: Audio stream reception

**Launch Commands:**

```bash
# Play music
roslaunch kuavo_audio_player play_music.launch

# Receive voice input
roslaunch kuavo_audio_receiver receive_voice.launch
```

### Motion Planning (`ros_plan/`)

**Key Components:**
- **kuavo30_moveit_config** / **kuavo40_moveit_config**: MoveIt configurations
- **moveit_interface_plan**: Python trajectory planner

### Robot Control (`dynamic_biped/`, `edgeboard_service/`, `kuavo_led/`)

**Key Components:**
- **dynamic_biped**: Robot control interface
- **edgeboard_service**: Edge board service
- **kuavo_led**: LED control

### Large Models (`kuavo_doubao_model/`, `kuavo_large_model/`)

**Purpose:** Integration with large language models and AI services.

### Localization (`ros_localization/`, `robot_localization/`)

**Key Components:**
- **nlink_parser**: UWB positioning (Nooploop LinkTrack)
- **robot_localization**: EKF-based state estimation

### Messages (`kuavo_msgs/`, `ocs2_msgs/`)

Custom ROS message definitions for robot state, poses, IMU data, and vision outputs.

## Robot Versions

The `robot_version` parameter controls LiDAR mounting configuration:
- `45` or `49`: Kuavo4/4Pro (MID360 inverted, `roll=180, pitch=0, yaw=0`)
- `52`: Kuavo5 (MID360 inverted + 180° rotated, `roll=180, pitch=0, yaw=180`)

Default is `45`. Kuavo5 requires explicit `robot_version:=52`.

## Important Topics & Services

### Navigation

| Topic/Service | Type | Purpose |
|--------------|------|---------|
| `/cmd_vel` | `geometry_msgs/Twist` | Velocity commands |
| `/Odometry` | `nav_msgs/Odometry` | Odometry from FAST-LIO |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2` | Registered point cloud |
| `/map` | `nav_msgs/OccupancyGrid` | Occupancy grid map |

### Sensors

| Topic | Type | Purpose |
|-------|------|---------|
| `/livox/lidar` | `sensor_msgs/PointCloud2` | Livox LiDAR raw data |

### Camera

| Topic | Type | Purpose |
|-------|------|---------|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | RGB camera |
| `/camera/depth/image_rect_raw` | `sensor_msgs/Image` | Depth camera |

## Directory Structure

```
nav_ws/
├── src/
│   ├── navigation_opensource/   # Navigation & SLAM
│   │   └── src/
│   │       ├── FAST_LIO/         # LiDAR odometry
│   │       ├── livox_ros_driver2/ # Livox driver
│   │       ├── kuavo_nav_demo/   # Navigation demos
│   │       ├── pcd2pgm_package/  # PCD to PGM conversion
│   │       └── ros_map_editor/   # Map editing tool
│   ├── kuavo_camera/             # Camera control
│   ├── ros_sensor_integration/   # Sensor drivers
│   ├── ros_vision/               # Vision processing
│   ├── ros_audio/                # Audio handling
│   ├── ros_plan/                 # Motion planning
│   ├── dynamic_biped/            # Robot control
│   ├── kuavo_led/                # LED control
│   ├── kuavo_msgs/               # Custom messages
│   ├── robot_localization/       # State estimation
│   └── ros_localization/         # UWB localization
├── build/                        # Build artifacts
├── devel/                        # Development files
└── installed/                    # Installed packages
```

## Common Development Tasks

### Build specific package
```bash
catkin build kuavo_nav_demo
```

### Clean build
```bash
catkin clean -b
```

### Check LiDAR configuration
```bash
roslaunch kuavo_nav_demo kuavo_build_map.launch
```

### Test with point cloud data (simulated)
```bash
# Convert PCD to PGM for testing
roslaunch pcd2pgm_package/pcd2pgm/launch/run.launch
```

### Monitor map with YAML fix
```bash
roslaunch kuavo_nav_demo map_yaml_monitor.launch monitor_dir:=/root/nav_ws/pgm_output
```

## External Dependencies

Python dependencies are managed separately. Key packages:
- opencv-python
- torch
- ultralytics
- livox_sdk
- PCL (Point Cloud Library)