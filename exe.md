  cd /root/nav_ws                                                                
  source devel/setup.bash                                                        
                                                                                 
  # 确保PCD文件在正确位置                                                        
  ls /root/nav_ws/sim_r.pcd                                                      
                                                                                 
  # 运行                                                                         
  roslaunch kuavo_nav_demo pcd_to_pgm.launch                                     
                                                                                 
  等待map话题出现后，手动保存地图：                                              
                                                                                 
  # 新终端                                                                       
  source /root/nav_ws/devel/setup.bash                                           
                                                                                 
  # 检查map话题                                                                  
  rostopic echo /map -n 1                                                        
                                                                                 
  # 如果有数据，保存地图                                                         
  rosrun map_server map_saver -f /root/nav_ws/pgm_output/sim_r                   
[200~  生成的文件

  /root/nav_ws/pgm_output/
  ├── sim_r.pgm    (645KB) - 2D占据栅格地图图像
  └── sim_r.yaml   (157B)  - 地图元数据

  地图参数

  - 分辨率: 0.05米/像素
  - 尺寸: 814 x 811 像素 (约 40.7m x 40.6m)
  - 原点: (-14.11, -15.81, 0.0) 米

  使用地图进行导航

  1. 启动导航（使用生成的地图）

  cd /root/nav_ws
  source devel/setup.bash

  # 修改导航配置使用新地图
  # 编辑 kuavo_nav_demo/launch/kuavo_nav_test.launch 中的地图路径

  roslaunch kuavo_nav_demo kuavo_nav_test.launch

  2. 或者手动指定地图路径

  # 方法A: 修改导航launch文件中的地图路径
  # 在 kuavo_nav_demo/launch/kuavo_localize.launch 中:
  # <node name="map_server" ... args="/root/nav_ws/pgm_output/sim_r.yaml" />

  # 方法B: 将地图复制到默认位置
  cp /root/nav_ws/pgm_output/sim_r.*
  /root/nav_ws/src/navigation_opensource/src/kuavo_nav_demo/maps/

  3. 查看地图

  # 查看PGM图像
  eog /root/nav_ws/pgm_output/sim_r.pgm
  # 或
  display /root/nav_ws/pgm_output/sim_r.pgm

