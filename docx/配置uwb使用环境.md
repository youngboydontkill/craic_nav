* 官方资料站：https://www.nooploop.com/download/
* 官方 ros 环境配置文档：https://www.yuque.com/nooploop/spseqo/hp6ib2?
* github 仓库链接：https://github.com/nooploop-dev/nlink_parser

# 环境配置说明

## 安装 USB 串口驱动

目前的Nooploop产品主要采用了两种USB转TTL串口芯片，CP210x和CH343，通常情况下，Linux自带CP210x的串口驱动，但是不带CH343的串口驱动。如果不确定产品使用的是哪一种，一般建议先按照以下链接安装CH343的驱动：https://github.com/WCHSoftGroup/ch343ser_linux

* clone 驱动仓库

```bash
git clone https://github.com/WCHSoftGroup/ch343ser_linux.git
```

* 进入驱动包的 driver 路径，执行下列命令

```bash
make
```

编译成功后可以看到 `ch343.ko` 模块

![安装串口驱动](./uwb_imgs/compile_driver_1.jpg)

```bash
sudo make load
sudo make install
```

![安装串口驱动](./uwb_imgs/compile_driver_2.jpg)

* 安装成功后执行 `ls -l /dev/ttyCH343USB*` 可以识别到对应的设备

```bash
kuavo@kuavo-NUC12WSKi7:~/tools/ch343ser_linux-main$ ls -l /dev/ttyCH343USB*
crw-rw---- 1 root dialout 170, 0 Jan 25 21:18 /dev/ttyCH343USB0
```

## 安装 Serial Library

* 如果运行ROS的该机器是第一次使用串口设备，需要开启串口操作权限：https://websistent.com/fix-serial-port-permission-denied-errors-linux/

由上一步的 ls 结果可知，只有 root 用户和 dialout 用户组有权限读写设备，我们需要把我们的用户添加到 dialout 用户组中

首先使用 `id -Gn kuavo` 命令确认当前用户是否属于 dialout 用户组

```bash
kuavo@kuavo-NUC12WSKi7:~$ id -Gn kuavo
kuavo adm cdrom sudo dip plugdev lpadmin lxd sambashare
```

添加用户至 dialout 用户组

```bash
sudo usermod -a -G dialout kuavo
```

重新登录后可以再用 id 指令查看是否添加成功

* 使用克隆指令下载串口库 `git clone https://github.com/nooploop-dev/serial.git`

进入 serial 路径，执行编译安装指令

```bash
make
make test
sudo make install
```

## 克隆仓库

* 使用以下命令将代码克隆到 src 路径下

```bash
git clone --recursive https://github.com/nooploop-dev/nlink_parser.git
```

其中 --recursive 参数要求在克隆时递归获取所有子模块仓库

* 克隆成功后回到上级目录执行编译指令（不直接使用 catkin_make 的原因与其他功能包有关）

```bash
catkin_make_isolated
```

* 修改 launch 文件，我们使用的是 LinkTrack 系列，需要修改 linktrack.launch，将里面的端口号按照实际值修改

```
<launch>
    <node pkg="nlink_parser" type="linktrack" name="linktrack0" output="screen">
        <param name="port_name" value="/dev/ttyCH343USB0" />
        <param name="baud_rate" value="921600" />
    </node>
</launch>
```

修改完成后调用 roslaunch 指令执行

```bash
roslaunch nlink_parser linktrack.launch
```

在出现提示 `nlink_linktrack_tagframe0 has been advertised,use 'rostopic echo /nlink_linktrack_tagframe0' to view the data` 后可以使用 echo 指令打印收到的数据

* 数据说明

```
role: 2
id: 0
local_time: 1345714
system_time: 1344200
voltage: 4.728000164031982
pos_3d: [1.0, 1.0, 1.0]
eop_3d: [2.549999952316284, 2.549999952316284, 2.549999952316284]
vel_3d: [0.0, 0.0, 0.0]
dis_arr: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
angle_3d: [0.0, 0.0, 0.0]
quaternion: [0.0, 0.0, 0.0, 0.0]
imu_gyro_3d: [0.0, 0.0, 0.0]
imu_acc_3d: [0.0, 0.0, 0.0]
```

dis：tag 到当前场地中各个基站的距离数据

pos：tag 在场地中的位置坐标

vel：tag 在场地中各个轴方向上的速度

eop：精度估计因子，当前场地上至少有 4 个基站时才有效，反应对当前定位坐标精度的估计，值越小精度越高

# 开发使用说明

## 上位机软件使用

LinkTrack 产品一般默认配置为标签 0(T0)进行发货，用户收到模块第一次使用时，需要在其它 UWB 模块都断电的情况下把每个模块通过 USB 线或 USB 转 TTL 模块依次连接电脑 NAssistant 软件进行一次参数配置，配置成功后数据均掉电保存在各个模块中，下次上电不用重新配置参数。注意统一系统中的所有模块要求固件版本保持一致

* 当前设备硬件版本：1.19
* 当前设备固件版本：4.0.2.162

点击设置按钮，修改角色和 ID 两个变量（ID 按 0~4 排序），然后点击写入参数按钮

![设置设备](./uwb_imgs/set_device_config.jpg)

## 场景搭建及标定


