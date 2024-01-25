# kuavo_ros_application



## 基础信息

* 用户名：kuavo
* 密码：leju_kuavo
* Ubuntu 版本：22.04

```bash
kuavo@kuavo-NUC12WSKi7:~$ lsb_release -a
No LSB modules are available.
Distributor ID:	Ubuntu
Description:	Ubuntu 22.04.3 LTS
Release:	22.04
Codename:	jammy
```

* 系统内核版本：6.2.0-26-generic

```bash
kuavo@kuavo-NUC12WSKi7:~$ uname -r
6.2.0-26-generic
```

## ArTag识别 ROS1 快速构建 
### （1） Quickstart
Starting with a working ROS installation 快速开始构建自己的Tag识别

```bash
mkdir -p ~/catkin_ws/src                # Make a new workspace 
cd ~/catkin_ws/src                      # Navigate to the source space
git clone https://github.com/AprilRobotics/apriltag.git                            # clone apriltag源码仓库
git clone https://www.lejuhub.com/ros-application-team/kuavo_ros_application.git   # Clone Apriltag library
git checkout ros1_main  # Clone Apriltag ROS wrapper
cd ~/catkin_ws          # Navigate to the workspace
rosdep install --from-paths src --ignore-src -r -y  # Install any missing packages
catkin_make_isolated    # Build all packages in the workspace (catkin_make_isolated will work also)
```
### （2）Launch启动
project launch list 
```bash
cd ~/catkin_ws 
source ~/ros_catkin_ws/install_isolated/local_setup.bash  # 引入目录 alias
source devel_isolated/setup.bash 

roslaunch realsense2_camera rs_camera.launch   # **启动所有相机功能**
roslaunch apriltag_ros continuous_detection.launch camera_name:=/camera/color image_topic:=image_raw  # **启动apriltag识别**
```


## 环境配置

* 原始镜像如果不包含 ssh 服务的话则无法远程登录，需要安装 ssh 服务

可以使用下面的命令查看 ssh 服务是否已经安装

```bash
dpkg -l | grep openssh-server
```

如果系统已经安装了 ssh 服务，将会显示与 openssh-server 相关的信息。

```bash
kuavo@kuavo-NUC12WSKi7:~$ dpkg -l | grep openssh-server
ii  openssh-server                             1:8.9p1-3ubuntu0.5                  amd64        secure shell (SSH) server, for secure access from remote machines
```

如果没有显示任何输出或者输出中没有 openssh-server 相关的信息，则表示 SSH 服务尚未安装，可以通过下面的命令进行安装

```bash
sudo apt update
sudo apt install openssh-server
```

安装成功后可以通过 ssh 命令远程登录到系统中

* 从 Ubuntu 18.04 开始，net-tools（包含 ifconfig、netstat 等命令）不再是默认安装的软件包，而是被 iproute2 取代

如果想要使用 ifconfig 等命令需要执行下列命令进行安装

```bash
sudo apt install net-tools
```

使用 iproute2 中的 ip 命令查询当前的 ip 地址等信息

```bash
ip addr show
```

## 开发环境配置  
### 安装ros2  
* C++ 版本：11.4.0
* Python 版本：3.10.12
* ROS2 版本：Humble Hawksbill，官方文档链接：https://docs.ros.org/en/humble/

安装步骤参考链接：https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html

每次运行前需要执行 source 指令设置环境，执行下列指令将 source 指令添加到 bash 配置文件中，方便后续使用

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

安装完成后启动两个终端进行测试，在第一个终端启动 C++ talker

```bash
kuavo@kuavo-NUC12WSKi7:~$ ros2 run demo_nodes_cpp talker
[INFO] [1699249788.302062448] [talker]: Publishing: 'Hello World: 1'
[INFO] [1699249789.302019353] [talker]: Publishing: 'Hello World: 2'
[INFO] [1699249790.302039400] [talker]: Publishing: 'Hello World: 3'
[INFO] [1699249791.302076056] [talker]: Publishing: 'Hello World: 4'
[INFO] [1699249792.302078688] [talker]: Publishing: 'Hello World: 5'
[INFO] [1699249793.302099463] [talker]: Publishing: 'Hello World: 6'
[INFO] [1699249794.302084377] [talker]: Publishing: 'Hello World: 7'
[INFO] [1699249795.302111023] [talker]: Publishing: 'Hello World: 8'
[INFO] [1699249796.302129680] [talker]: Publishing: 'Hello World: 9'
```

在另一个终端启动 Python listener

```bash
kuavo@kuavo-NUC12WSKi7:~$ ros2 run demo_nodes_py listener
[INFO] [1699249818.312333211] [listener]: I heard: [Hello World: 31]
[INFO] [1699249819.305027003] [listener]: I heard: [Hello World: 32]
[INFO] [1699249820.304173906] [listener]: I heard: [Hello World: 33]
[INFO] [1699249821.304101842] [listener]: I heard: [Hello World: 34]
[INFO] [1699249822.304557827] [listener]: I heard: [Hello World: 35]
[INFO] [1699249823.304052685] [listener]: I heard: [Hello World: 36]
[INFO] [1699249824.304549274] [listener]: I heard: [Hello World: 37]
```

### 安装 rqt（在 ROS 2 中，rqt 是一个图形化工具框架，用于可视化和调试 ROS 2 系统。它提供了一系列的插件和界面，使用户能够以图形化的方式监视和控制 ROS 2 的各个方面）  

```bash
sudo apt update
sudo apt install ~nros-humble-rqt*
```

### 安装 colcon 工具（ROS 2中用于构建和管理软件包的工具）  

```bash
sudo apt install python3-colcon-common-extensions
```

### 安装librealsense SDK  
1.添加公钥：  
```bash
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp | sudo tee /etc/apt/keyrings/librealsense.pgp > /dev/null
```

2.安装HTTPS支持：
```bash
sudo apt-get install apt-transport-https
```

3.将服务器添加到存储库列表
```bash
echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] https://librealsense.intel.com/Debian/apt-repo `lsb_release -cs` main" | \
sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update
```

4.安装库文件
```bash
sudo apt-get install ros-noetic-realsense2-camera
sudo apt-get install librealsense2-utils
```