# 从PCD重新生成PGM地图

## 方法1: 使用Python脚本（推荐）

在Docker容器中运行：

```bash
# 进入容器
docker exec -it ca1e38b837e4 bash

# 进入工作目录
cd /root/nav_ws
source devel/setup.bash

# 运行转换脚本
rosrun kuavo_nav_demo pcd_to_pgm.py \
  --pcd /root/nav_ws/src/robots_localization/map/sim_r.pcd \
  --output /root/nav_ws/src/kuavo_nav_demo/maps/ \
  --name sim_r \
  --resolution 0.05 \
  --z-min -0.5 \
  --z-max 2.0
```

参数说明：
- `--pcd`: PCD文件路径
- `--output`: 输出目录
- `--name`: 地图名称
- `--resolution`: 栅格分辨率(米/像素)，默认0.05
- `--z-min`: 最小高度(米)，默认-0.5
- `--z-max`: 最大高度(米)，默认2.0

## 方法2: 使用pcd2pgm工具

```bash
# 进入容器
docker exec -it ca1e38b837e4 bash

cd /root/nav_ws
source devel/setup.bash

# 运行转换
roslaunch kuavo_nav_demo pcd_to_pgm.launch
```

## 验证地图

### 1. 检查生成的文件

```bash
ls -la /root/nav_ws/src/kuavo_nav_demo/maps/sim_r.*

# 应该看到:
# sim_r.pgm
# sim_r.yaml
```

### 2. 查看YAML配置

```bash
cat /root/nav_ws/src/kuavo_nav_demo/maps/sim_r.yaml
```

### 3. 测试地图加载

```bash
# 启动map_server测试
rosrun map_server map_server /root/nav_ws/src/kuavo_nav_demo/maps/sim_r.yaml

# 检查/map话题
rostopic echo /map -n 1
rostopic echo /map_metadata -n 1
```

### 4. 查看PGM图像

```bash
# 在容器内查看（如果安装了图像工具）
display /root/nav_ws/src/kuavo_nav_demo/maps/sim_r.pgm

# 或使用Python查看
python3 << 'EOF'
import cv2
img = cv2.imread('/root/nav_ws/src/kuavo_nav_demo/maps/sim_r.pgm', cv2.IMREAD_GRAYSCALE)
print(f"图像尺寸: {img.shape}")
print(f"像素值范围: {img.min()} - {img.max()}")
# 0=occupied(黑色), 254=free(白色)
occupied = np.sum(img < 50)
free = np.sum(img > 200)
print(f"占据像素数: {occupied}")
print(f"空闲像素数: {free}")
EOF
```

## 参数调整建议

### 针对不同场景

#### 室内环境（桌子、椅子等）

```bash
rosrun kuavo_nav_demo pcd_to_pgm.py \
  --pcd /root/nav_ws/src/robots_localization/map/sim_r.pcd \
  --output /root/nav_ws/src/kuavo_nav_demo/maps/ \
  --name sim_r \
  --resolution 0.05 \
  --z-min 0.0 \
  --z-max 1.5
```

#### 室外/半室外环境

```bash
rosrun kuavo_nav_demo pcd_to_pgm.py \
  --pcd /root/nav_ws/src/robots_localization/map/sim_r.pcd \
  --output /root/nav_ws/src/kuavo_nav_demo/maps/ \
  --name sim_r \
  --resolution 0.05 \
  --z-min -0.2 \
  --z-max 2.5
```

#### 高精度地图（更多细节）

```bash
rosrun kuavo_nav_demo pcd_to_pgm.py \
  --pcd /root/nav_ws/src/robots_localization/map/sim_r.pcd \
  --output /root/nav_ws/src/kuavo_nav_demo/maps/ \
  --name sim_r \
  --resolution 0.03 \
  --z-min -0.5 \
  --z-max 2.0
```

#### 低精度地图（更快计算）

```bash
rosrun kuavo_nav_demo pcd_to_pgm.py \
  --pcd /root/nav_ws/src/robots_localization/map/sim_r.pcd \
  --output /root/nav_ws/src/kuavo_nav_demo/maps/ \
  --name sim_r \
  --resolution 0.10 \
  --z-min -0.5 \
  --z-max 2.0
```

## 故障排除

### 1. PCD文件不存在

```bash
ls -la /root/nav_ws/src/robots_localization/map/sim_r.pcd
```

如果不存在，检查PCD文件路径是否正确。

### 2. open3d未安装

```bash
pip3 install open3d
```

### 3. PGM图像为全黑

原因：所有点都被过滤掉了

解决：调整 `--z-min` 和 `--z-max` 参数

### 4. PGM图像为全白

原因：没有点被投影到栅格中

解决：检查点云数据，调整边界扩展参数

### 5. 地图尺寸过大/过小

解决：调整 `--resolution` 参数
- 更小的分辨率（如0.03）= 更大的地图文件
- 更大的分辨率（如0.10）= 更小的地图文件

## 重新生成后重启导航

```bash
# 停止当前导航
# Ctrl+C 停止所有节点

# 重新启动导航
roslaunch kuavo_nav_demo kuavo_nav_test_rm_sentry.launch rviz:=true
```