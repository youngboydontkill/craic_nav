## Overviews

- 预备知识

- 运行环境

- 配置说明

- 运行案例

## 预备知识

在运行案例之前，我们默认您已掌握以下知识：

- 熟悉 kuavo 实物机器人的启动、操作步骤

- // TODO : add more....

## 目录结构

因为整个 kuavo_ros_application 集成了好几种功能包，比如音频流、视觉识别、激光雷达等。但在本案例中，我们仅关心相机视觉方面的apriltag 检测识别功能包，以下是我们主要关系的目录：

```bash
docs/ # 文档目录，包含了环境搭建、示例使用说明
src/
|-- dynamic_biped 
|-- ros_plan
    |-- kuavo30_moveit_config  # 3代机器人相关的moveit 规划控制器
    |-- kuavo40_moveit_config  # 4代机器人相关的moveit 规划控制器
    |-- moveit_interface_plan  # 封装的执行器、控制器、规划器等接口
    `-- pick_apriltag_sponge_demo # apriltag 海绵块抓取案例
|-- ros_robotModel # URDF 模型
    |-- biped_s3   # 3代头
    `-- biped_s4   # 4代头 
|-- ros_sensor_integration # realsensor 依赖包
`-- ros_vision
    |-- detection_apriltag # apriltag 检测的ROS节点
    |-- detection_yolo # 不关心， 可以CATKIN_IGNORE忽略
```

因此，对于有些我们没有用到的功能包，我们可以在对应的目录下创建`CATKIN_IGNORE`文件，选择编译时忽略这些包（编译时这些无用的包可能会报错）。

## 运行环境说明

如果不需要其他功能包可以在对应的文件夹下添加文件`CATKIN_IGNORE`  表示不需要按照编译该功能包。

// TODO    

## 配置说明

以下配置需要按实际情况进行修改：

- 配置 ROS master 环境

- 测量 apriltag 的实际大小（单位m），并修改对应的配置环境

- moveit 配置抓取手臂和规划容忍度

**1.配置 ROS master 环境**

首先，我们在机器人头部有一个NUC（连接着相机），以及在机器人躯干有一个NUC（用于控制机器人本体）。

1. 确保两个NUC连接的是一个WIFI（或互相访问网络是通畅的）

2. 选择下位机（躯干NUC）作为rosmaster

3. 配置上位机（头部NUC的ROS环境变量）

4. 使用与实物机器人相符合的 URDF 模型

下位机（躯干NUC）配置：

```bash
# 首先查看下位机的IP地址，
ip addr # 假如是 192.168.3.15
vim ~/.bashrc # 编辑~/.bashrc文件
export ROS_MASTER_URI=http://localhost:11311 #添加或者修改内容为此行
source ~/.bashrc # 修改完毕，生效环境变量
# 查看 roscore 是否已经运行
ps -ef |grep roscore #已运行则kill后重新启动 roscore
# 启动 roscore
roscore &
```

上位机配置（头部NUC）：

```bash
vim ~/.bashrc

# 添加以下内容，设置rosmaster为下位机的地址
ROS_MASTER_URI=http://192.168.3.15:11311 # 192.168.3.15 替换为实际下位机地址

source ~/.bashrc #保存退出后，执行
```

**2.配置 apriltag 的实际大小**

修改`~/src/ros_vision/detection_apriltag/apriltag_ros/config/tags.yaml`文件，将对应 Id 的大小修改成实际测量得到的 apriltag 大小。

```bash
    {id: 0, size: 0.042, name: 'tag_0'},
    {id: 1, size: 0.042, name: 'tag_1'},
    {id: 2, size: 0.042, name: 'tag_2'},
    {id: 3, size: 0.04, name: 'tag_3'},
```

**3.moveit 配置抓取手臂和规划容忍度**

修改`~/src/ros_plan/moveit_interface_plan/scripts/config/config.json`文件配置以下内容：

- 用左手抓取：
  
  - move_group_name 配置为 `"l_arm_group"`
  
  - gripper_name 配置为 `"l_hand_eff"`
  
  - joint_name 配置为 `["l_arm_pitch", "l_arm_roll", "l_arm_yaw", "l_forearm_pitch", "l_hand_yaw", "l_hand_pitch", "l_hand_roll"]`

- 用右手抓取：
  
  - move_group_name 配置为 `"r_arm_group"`
  
  - gripper_name 配置为 `"r_hand_eff"`
  
  - joint_name 配置为 `["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]`

- 其他参数（根据实际情况修改）：
  
  ```
  "planner_id"                :"RRTstar",      // RRT规划算法
  "num_planning"              :3,              // 一次规划里的重规划次数（3次规划后进行优化，选取方差最小的输出轨迹）
  "planning_time"             :0.2,            // 规划时间 
  "planning_frame"            :"base_link",    // 规划的frame
  
  "max_vel_scaling_factor"    :1,              // 速度缩放因子
  "max_acc_scaling_factor"    :1,              // 加速度缩放因子
  
  "joint_tolerance"           :0.01,            // 关节容忍度（关节误差）单位m -- 目前为1cm
  "orientation_tolerance"     :0.01,            // 姿态容忍度 单位m -- 目前为1cm
  "position_tolerance"        :0.01,            // 位置容忍度 单位m -- 目前为1cm
  
  "publish_rate"              :10,             // 发布速率 
  "gripper_motion_time"       :1               
  ```

**4.使用与实物机器人相符合的 URDF 模型**

修改文件`~/src/dynamic_biped/launch/sensor_robot_enable.launch`中的以下内容：

- 将 `biped_s3`替换为于实物机器人相符合，比如 4 代的 `biped_s4`

```
 <!-- 机器人全身关节tf树 biped_s4.urdf 发布 -->
    <include file="$(find urdf_tutorial)/launch/display.launch">
        <arg name="model" value="$(find biped_s3)/urdf/biped_s3.urdf" />
    </include>
```

## 启动

### 校准模式

如你所见，头部的相机相对于水平面是有一定倾斜角度的。虽然相机在 URDF 中的角度是通过 SolidWorks 导出的，在仿真环境中不会存在问题，但是在实物装配或者日益使用的过程中，实际相机的倾斜角度可能会与 URDF 中的不符。

因此，我们需要进行标定。

可以将 apriltag 摆放在机器人前面（相机可视范围内），然后运行`rostopic echo /robot_tag_info`或者`rostopic echo /tag_detections`，查看是否有结果输出。

#### 1. 在下位机（躯干NUC）上启动  roscore

```bash
ps -ef|grep roscore  # 查看roscore进程是否存在
roscore & # 不存在则启动，已启动则忽略
```

#### 2. 在上位机（头部NUC）启动 检测 apriltag 的 ROS 节点

```bash
# 在此默认您已经编译好对应的ROS安装包，若尚未编译请先编译
# 进入 kuavo_ros_application 目录，执行以下
source devel/setup.bash
exp1 # 或者 export DISPLAY=:1.0
roslaunch dynamic_biped sensor_robot_enable.launch # 启动 ROS 节点
```

#### 3.  在下位机（躯干NUC）上启动 kuavo 程序

此步骤与常规启动 kuavo 程序无其他区别。

```bash
# 进入 kuavo 或者 kuavo_opensource 的 catkin workspace 目录
cd catkin_ws
sudo su
source devel/setup.bash
# 手臂电机 Set zero
sudo sh ./src/kuavo/lib/ruiwo_controller/Setzero.sh
# 校准机器，摆正脚踝、手臂等等
rosrun dynamic_biped highlyDynamicRobot_node --real --cali
# 运行启动
rosrun dynamic_biped highlyDynamicRobot_node --real
```

#### 4. 校准

// TODO   

### 运行模式

 在此默认您已经完成配置修改和校准相机和机器人等操作，在运行案例之前，请确保前提步骤已完成：

- 下位机已启动 roscore

- 上位机已启动 apriltag 检测节点

- 下位机已启动 kuavo 程序

#### 运行抓取海绵块案例的 ROS 节点

首先，执行以下命令，添加 pydrake 的环境变量：

```bash
export PYTHONPATH=${PYTHONPATH}:/usr/lib/python3/dist-packages:/usr/local/lib/python3.8/dist-packages
export PATH="/opt/drake/bin${PATH:+:${PATH}}"
export PYTHONPATH="/opt/drake/lib/python$(python3 -c 'import sys; print("{0}.{1}".format(*sys.version_info))')/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
```

将海绵块摆在合理的区域，然后执行：

```bash
source devel/setup.bash
roslaunch pick_apriltag_sponge_demo  pick_apriltag_sponge_demo.launch  
```
