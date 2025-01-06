# AprilTag 视觉检测程序

### 代码说明
代码属于上位机视觉检测程序，在kuavo_ros_application/demo_test文件下。
#### 功能

该程序通过 ROS 和 Intel RealSense D435 相机，实现了 AprilTag 二维码的实时检测，可以获取标签的三维位置信息并通过 RViz 进行可视化显示。


#### 主要组件

1. **启动脚本 (start_apriltag_detection.sh)**:
   - 配置 ROS 环境
   - 启动 RealSense 相机节点
   - 启动 AprilTag 检测节点
   - 启动 RViz 可视化工具
   - 启动位置检测 Python 程序

2. **位置检测程序 (relative_distance.py)**:
   - 功能：订阅 AprilTag 检测结果，解析并输出标签位置信息
   - 输入：`/tag_detections` 话题的 AprilTag 检测消息
   - 输出：检测到的标签 ID 和三维位置信息

3. **RViz 配置 (apriltag_detection.rviz)**:
   - 配置可视化界面布局
   - 显示标签检测图像流

#### 坐标系说明

AprilTag 检测使用相机坐标系：
- X 轴：向右为正
- Y 轴：向下为正
- Z 轴：沿相机光轴向前为正
- 原点：在相机光学中心

### 使用方法

1. **环境准备**:
   ```bash
   chmod +x start_apriltag_detection.sh
   ```

2. **设置标签参数**:
ID和size要与识别apriltag码的ID和size一致,size单位为米：
参数文件在apriltag_detection/config里的tags.yaml中：
```bash
standalone_tags:
  [
    {id: 0, size: 0.042, name: 'tag_0'},
    {id: 1, size: 0.042, name: 'tag_1'},
    {id: 2, size: 0.04, name: 'tag_2'},
    {id: 3, size: 0.04, name: 'tag_3'},
    {id: 4, size: 0.04, name: 'tag_4'},
    {id: 5, size: 0.04, name: 'tag_5'},
    {id: 6, size: 0.04, name: 'tag_6'},
    {id: 7, size: 0.04, name: 'tag_7'},
    {id: 8, size: 0.04, name: 'tag_8'},
    {id: 9, size: 0.04, name: 'tag_9'},
  ]
```

3. **启动程序**:
   ```bash
   ./start_apriltag_detection.sh
   ```

### 注意事项

1. 确保 RealSense D435 相机已正确连接
2. 标签尺寸单位为米
3. 检测结果会实时在终端输出
4. 使用 Ctrl+C 可以正常停止所有节点
5. 打印出来的april码，需用尺子精确测量，以防打印放大或缩放。
### 总结

该程序提供了一个完整的 AprilTag 视觉检测解决方案，通过 ROS 框架集成了相机驱动、标签检测、位置计算和可视化显示功能。用户可以通过该程序实现对 AprilTag 标签的实时检测和位置测量。

