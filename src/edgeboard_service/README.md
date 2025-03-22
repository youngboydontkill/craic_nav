# 一、项目说明
百度板子部署yolov3模型用于目标检测任务，将结果发送给上位机，上位机进行语音播报
注：这里使用上位机外接扬声器进行播报

# 二、项目结构
``` bash
edgeboard_service  # 自定义的服务通信功能包
├─ scripts
│  ├─ eb_test_client.py  # 客户端测试
│  ├─ eb_test_server.py  # 服务端测试
│  ├─ tts_ws_python3_demo.py  #科大讯飞模型调用案例
│  └─ upper_client.py    # 上位机执行此代码
├─ srv
│  └─ EbMessage.srv  # 服务消息
└─ yolov3-python  # yolo模型部署
  ├─ model  # 模型文件
  ├─ tools
  │  ├─ edgeboard_server.py   # 百度板执行此代码
  │  ├─ infer_demo.py  # 测试
  │  ├─ paddle_postprocess.py  # 测试
  │  ├─ paddle_preprocess.py  # 测试
  │  └─ test.py  # 测试
  ├─ vis.jpg  # 测试输出结果图片
  └─ yolo  # 模型调用及分析
```

# 三、代码位置
  - `https://www.lejuhub.com/ros-application-team/kuavo_ros_application/-/tree/test-zhangzhuo/src/edgeboard_service`

# 四、环境配置
* 百度板：
  - 将本功能包（`edgeboard_service`文件夹）拷贝至百度板上
  - 参考`kuavo_ros_application/src/edgeboard_service/yolov3-python/README.md`配置模型部署环境
  - 参考`kuavo_ros_application/src/edgeboard_service/配置功能包.md`配置服务通信功能包
* 上位机：
  - 参考`kuavo_ros_application/src/edgeboard_service/配置功能包.md`配置服务通信功能包

# 五、运行
  - 确保上位机与百度板局域网通信正常
  - 如果使用下位机作为ros主机，需启动一个launch或直接在`sudo su`下`roscore`
* 百度板：
  - - `cd kuavo_ros_application`
  - - `cd src/edgeboard_service/yolov3-python/`
  - - `python3 tools/edgeboard_server.py`
  - - 使用参数打印信息和可视化`python3 tools/edgeboard_server.py --visualize --with_profile`
    cd kuavo_ros_application  # 进入下位机工作空间(根据实际部署目录切换)
    
* 上位机:
  - 启动上位机程序
  - - `cd kuavo_ros_application`
  - - `sros1`
  - - `source /opt/ros/noetic/setup.bash`
  - - `source devel/setup.bash`
  - - `roslaunch dynamic_biped load_robot_head.launch`
  - - 注：如果以其他方式启动摄像头，需相应修改`/src/edgeboard_service/yolov3-python/tools/edgeboard_server.py`文件中`class SubscriberNode:`类初始化时`rospy.Subscriber()`订阅的话题

  - 启动服务请求
  - - `cd kuavo_ros_application`
  - - `cd src/edgeboard_service/`
  - - `python3 scripts/upper_client.py`

# 六、测试结果
* 图片处理结果\
![](img/vis.jpg)

* 上位机客户端终端（warning是由于未接扬声器，接了之后warning就会消失）\
![](img/上位机.png)

* 上位机语音输出内容
  - 检测完成
  - 开始播报
  - 我看到一个杯子
  - 我看到两个电视（已将“电视”修改为“显示器”）
  - 我看到两个键盘
  - 播报结束

* 百度板服务端终端\
![](img/百度板终端.png)

* 百度板流程图\
![](img/百度板流程图.png)