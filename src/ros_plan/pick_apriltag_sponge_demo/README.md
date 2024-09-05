# apriltag 海绵块抓取案例 - 右手

## Overviews

- 物料准备

- 预备知识

- 运行环境

- 配置说明

- 运行案例

- 快速启动

## 物料准备

本小节内容请阅读**物料说明与标定**文档，并打印该目录下`打印材料-`开头的PDF文件。

## 预备知识

在运行案例之前，我们默认您已掌握以下知识：

- 熟悉 kuavo 实物机器人的校准、启动、控制等操作步骤

- 会使用 Linux 的基本命令

如果您不熟悉对应的步骤，可自行到对应的仓库阅读文档。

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

对于有些我们没有用到的功能包，我们可以在对应的目录下创建`CATKIN_IGNORE`文件，选择编译时忽略这些包（因为编译这些无用的包可能会报错）。

## 运行环境说明

#### 上位机

在本案例及以下行文中，上位机一概指的是头部的NUC。上位机器的环境如下：

用户名：kuavo 密码：leju_kuavo

```bash
kuavo@kuavo-NUC12WSKi7:~$ lsb_release -a
No LSB modules are available.
Distributor ID:    Ubuntu
Description:    Ubuntu 22.04.3 LTS
Release:    22.04
Codename:    jammy
```

#### 下位机

在本案例及以下行文中，下位机一概指的是躯干的NUC连接着摄像头，也就是运行 kuavo 、控制机器人本体的电脑。

用户名：lab  密码：三个空格

```bash
 lab@NUC11TNKi7:~/$ hostnamectl 
   Static hostname: NUC11TNKi7
         Icon name: computer-desktop
           Chassis: desktop
        Machine ID: 955bc2c6074f48d0a34b97d25e24c99b
           Boot ID: 469498f9c08846a3b201702324bfae95
  Operating System: Ubuntu 20.04.6 LTS
            Kernel: Linux 5.15.158-rt76
      Architecture: x86-64
```

#### 安装依赖包

本案例编译和运行依赖的开发包在`tools/install_deps.sh`中已有罗列，可直接运行以下命令安装：

```bash
sudo sh src/ros_plan/pick_apriltag_sponge_demo/tools/install_deps.sh
```

#### 编译

以下步骤在上位机操作：

```bash
git clone -b chenmingfu/dev/apriltag-pick-sponge-demo \
https://www.lejuhub.com/ros-application-team/kuavo_ros_application.git

cd ~/kuavo_ros_application # 替换成您实际

# 安装依赖
sudo sh src/ros_plan/pick_apriltag_sponge_demo/tools/install_deps.sh 
catkin build # 编译
```

以下步骤在下位机操作：

```bash
# 编译 kuavo
mkdir -p catkin_kuavo_ws/src && cd catkin_kuavo_ws/src
git clone https://www.lejuhub.com/highlydynamic/kuavo_opensource.git
cd ../
catkin_make

# 编译本案例
cd ..
git clone -b chenmingfu/dev/apriltag-pick-sponge-demo \
https://www.lejuhub.com/ros-application-team/kuavo_ros_application.git

cd kuavo_ros_application
# 安装依赖
sudo sh src/ros_plan/pick_apriltag_sponge_demo/tools/install_deps.sh
touch ros_sensor_integration/CATKIN_IGNORE # 下位机不需要编译 
catkin build # 编译
```

在编译`kuavo_ros_application`时，如果不需要其他功能包可以在对应的文件夹下添加文件`CATKIN_IGNORE`  表示不需要按照编译该功能包。

## 配置说明

您需要完成以下配置操作：

- 配置 kuavo 的 topic 发布频率和手臂执行速度

- 配置 apriltag 的实际大小

- 配置 ROS master 环境

- 配置与实物机器人相符合的 URDF 模型

- 配置抓取的apriltag ID

- moveit 配置抓取手臂和规划容忍度

#### 1.配置 kuavo 的 topic 发布频率

修改下位机 kuavo_opensource 仓库中的代码，将下面文件`ros_package/src/main.cc`中的`100`改成`1`：

```c
 while (ros::ok())
    {
        if (low_rate_count++ % 100 == 0) 
// 修改为 if (low_rate_count++ % 1 == 0) 
```

修改文件`lib/ruiwo_controller/ruiwo_actuator.py`，将下面的`0.01`改成`0.05`：

```python
velocity_factor = 0.01 # 修改成 0.05 手臂电机执行地快些
```

#### 2. 配置 apriltag 实际大小

用尺测量 apriltag 的实际大小（黑色区域），并修改上位机/下位机的`~/src/ros_vision/detection_apriltag/apriltag_ros/config/tags.yaml`文件，将对应 Id 的大小修改成实际测量得到的 apriltag 大小。

```
    {id: 0, size: 0.042, name: 'tag_0'}, # 修改成实际大小 比如4.2cm 就是0.042
    {id: 1, size: 0.042, name: 'tag_1'}, # 修改成实际大小 比如4.2cm 就是0.042
    {id: 2, size: 0.042, name: 'tag_2'}, # 修改成实际大小 比如4.2cm 就是0.042
    {id: 3, size: 0.04, name: 'tag_3'}, # 修改成实际大小 比如4.0cm 就是0.04
```

#### 3. 配置 ROS master 环境

- 请确保上位机和下位机连接的是一个 WIFI（或互相访问网络是通畅的）

- 我们选择下位机作为 ROS master

- 需要完成上位机和下位机的 ROS 配置

下位机配置：

```bash
# 首先查看下位机的IP地址，
ip addr # 假如是 192.168.3.15
vim ~/.bashrc # 编辑~/.bashrc文件
export ROS_MASTER_URI=http://localhost:11311 #添加或者修改内容为此行
source ~/.bashrc # 修改完毕，生效环境变量
```

上位机配置：

```bash
vim ~/.bashrc

# 添加以下内容，设置rosmaster为下位机的地址
ROS_MASTER_URI=http://192.168.3.15:11311 # 192.168.3.15 替换为实际下位机地址

source ~/.bashrc #保存退出后，执行
```

#### 4. 配置与实物机器人相符合的 URDF 模型

修改文件`src/dynamic_biped/launch/sensor_robot_enable.launch`中的以下内容：

- 将 `biped_s3`替换为于实物机器人相符合，比如 4 代的 `biped_s4`
- biped_s3 是 4.1 的机器人模型，即白色躯干，头部不可以移动的那代
- biped_s4 银色躯干， 头部能左右上下移动的那代

```xml
 <!-- 机器人全身关节tf树 biped_s4.urdf 发布 -->
    <include file="$(find urdf_tutorial)/launch/display.launch">
        <arg name="model" value="$(find biped_s3)/urdf/biped_s3.urdf" />
    </include>
```

#### 5. 配置抓取的apriltag ID

**注意：** apriltag 上有对应的 ID， 请修改文件`src/ros_plan/pick_apriltag_sponge_demo/scripts/pick_apriltag_sponge_demo.py`代码中如下内容与其一致：

```
TAG_ID = 2                  # 检测识别的 AprilTag ID
```

#### 6. moveit 配置抓取手臂和规划容忍度

**如果您是非开发使用人员，可直接跳过此步骤。**

修改`src/ros_plan/moveit_interface_plan/scripts/config/config.json`文件配置以下内容：

**不建议使用左手抓取，因为我们的案例暂时都是在右手下进行测试的，除非您是开发人员。**

- **用右手抓取**：
  
  - move_group_name 配置为 `"r_arm_group"`
  
  - gripper_name 配置为 `"r_hand_eff"`
  
  - joint_name 配置为 `["r_arm_pitch", "r_arm_roll", "r_arm_yaw", "r_forearm_pitch", "r_hand_yaw", "r_hand_pitch", "r_hand_roll"]`

- 用左手抓取：
  
  - move_group_name 配置为 `"l_arm_group"`
  
  - gripper_name 配置为 `"l_hand_eff"`
  
  - joint_name 配置为 `["l_arm_pitch", "l_arm_roll", "l_arm_yaw", "l_forearm_pitch", "l_hand_yaw", "l_hand_pitch", "l_hand_roll"]`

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

## 启动运行

### 校准模式

如你所见，头部的相机相对于水平面是有一定倾斜角度的。虽然相机在 URDF 中的角度是通过 SolidWorks 导出的，在仿真环境中不会存在问题，但是在实物装配或者日益使用的过程中，实际相机的倾斜角度可能会与 URDF 中的不符。因此，我们需要进行标定。

可以将 apriltag 摆放在机器人前面（相机可视范围内），然后运行`rostopic echo /robot_tag_info`或者`rostopic echo /tag_detections`，查看是否有结果输出。

#### 1. 在下位机上启动  roscore

```bash
ps -ef|grep roscore  # 查看roscore进程是否存在
roscore & # 不存在则启动，已启动则忽略
```

#### 2. 在上位机启动检测 apriltag 的 ROS 节点

成功启动请保持其持续运行，

```bash
# 在此默认您已经编译好对应的ROS安装包，若尚未编译请先编译
# 进入 kuavo_ros_application 目录，执行以下
source devel/setup.bash
export DISPLAY=:1.0
roslaunch dynamic_biped sensor_robot_enable.launch # 启动 ROS 节点
```

#### 3. 检查识别效果

将打印出来的apriltag A4纸张整齐地放在桌面上，遮挡其他 apriltag 使得纸面上只保留两个 apirltag。（可以用纸张盖住其他apriltag，注意保留的两个apriltag ID 不要一样）。

然后执行如下命令，可以看到相机识别输出 tag 的位置信息：

```bash
rostopic echo /robot_tag_info
```

用尺子测量两个 apriltag 的实际距离（如下图，**实际还请重新测量**），然后对比相机检测到的tag位置，查看他们之间的误差（误差不要超过1～2cm），**如果误差过大，那么说明相机或者某些配置不正确了**。

![](docs/img/A4.jpg)

![](docs/img/robot_tag_info.jpg) 

#### 4.  在下位机上启动 kuavo 程序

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

运行成功后，正常按`o`是机器人保持站立，并参考**物料说明与标定**文档中的桌子和海绵块位置进行摆放。

![](docs/img/zero-cali.jpg)

#### 5. 让机器人站立后，重复步骤3

机器人站立后，重新在检验一下相机识别的tag位置误差是否在可接受范围内。  

### 运行

 在此小节，默认您已经完成配置修改和校准相机和机器人等操作，在运行案例之前，请确保前提步骤已完成：

- 下位机已启动 roscore

- 上位机已启动 apriltag 检测节点

- 下位机已启动 kuavo 程序

#### 运行抓取海绵块案例的 ROS 节点

首先，执行以下命令，添加 pydrake 的环境变量：

```bash
cd kuavo_ros_application #进入到你案例目录
# 执行一下命令
export PYTHONPATH=${PYTHONPATH}:/usr/lib/python3/dist-packages:/usr/local/lib/python3.8/dist-packages
export PATH="/opt/drake/bin${PATH:+:${PATH}}"
export PYTHONPATH="/opt/drake/lib/python$(python3 -c 'import sys; print("{0}.{1}".format(*sys.version_info))')/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
```

将海绵块摆在合理的区域，然后执行：

```bash
source devel/setup.bash
roslaunch pick_apriltag_sponge_demo  pick_apriltag_sponge_demo.launch  
```

执行该操作后，如果海绵块不合理的区域内，屏幕会打印出红色的`Bad`字样和做出握拳的手势，这时请轻微地移动海绵块到合理的区域，直到屏幕上打印出绿色的`OK`字样和作出OK的手势。

![](docs/img/feedback.png)

然后根据屏幕提示，按下`Enter`按键，开始规划抓取海绵块。

![](docs/img/adjust.jpg)

如果发现把海绵块摆放到多个位置，灵巧手都是如上图这样，距离海绵块还有一定的距离。那么请：

- 尝试重新把手臂电机摆正，然后执行 Setzero.sh 脚本

- 修改代码中的以下内容，添加微小的偏移值，如上图此时可以把Y的偏移往+的方向加一点点（1～1.5cm）。
  
  ```
  X_TO_MOVEIT_OFFSET = -0.010  # X轴偏移量 -1.0cm
  Y_TO_MOVEIT_OFFSET = -0.010 # Y轴偏移量 -1.0cm
  Z_TO_MOVEIT_OFFSET = 0.010  # Z轴偏移量 +1.0cm
  ```

## 快速启动

请阅读 docs 目录下的快速启动文档。