# Demo - pick/putdown basket!

## 编译

```bash
catkin build ocs2_msgs dynamic_biped pick_basket apriltag_ros
```

## 启动

```bash
roslaunch pick_basket pick_basket.launch 
```

## 客户端调用示例

启动服务：

```bash
# 启动服务
source devel/setup.bash
roslaunch pick_basket pick_basket.launch
```

客户端调用：

```bash
source devel/setup.bash
# src/pick_basket/scripts/tests/pick_basket_client_test.py
rosrun pick_basket pick_basket_client_test.py 
```

## ROS 接口

节点名称：pick_basket_service_node

**/pick_basket**

```bash
uint8 action  # 0 - 抓取, 1 - 放置
uint8 tag_id  
---
bool result   # true - 成功，false - 失败
string message
```

- action: 动作指令

- tag_id: tag 参考id

## 调试

### 原地抓取

```bash
source devel/setup.bash
rosrun pick_basket pick_basket.py
# 或者
python3 src/pick_basket/scripts/pick_basket.py
```

### 靠近

```bash
python3 src/pick_basket/scripts/close_to_tag.py
```

### Mock 工具

mock 发布`/robot_tag_info`话题数据，用于测试。

```bash
python3 src/pick_basket/scripts/tests/mock_tag_publisher.py
```

### 仿真测试

- 启动 roscore 

- 启动 OCS2 节点

- 启动 mock 工具

- 启动服务节点

- 运行客户端调用示例
