#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import re
import time
import rospy
import rospkg
from watchdog.observers import Observer
from watchdog.events import FileSystemEventHandler
from std_msgs.msg import String

class MapYamlHandler(FileSystemEventHandler):
    """监控地图YAML文件并修正NaN值"""
    
    def __init__(self, monitor_dir=None):
        """初始化监控目录"""
        if monitor_dir is None:
            # 默认监控kuavo_nav_demo/maps目录
            rospack = rospkg.RosPack()
            self.monitor_dir = os.path.join(rospack.get_path('kuavo_nav_demo'), 'maps')
        else:
            self.monitor_dir = monitor_dir
            
        rospy.loginfo(f"开始监控目录: {self.monitor_dir}")
        # 确保目录存在
        if not os.path.exists(self.monitor_dir):
            try:
                os.makedirs(self.monitor_dir)
                rospy.loginfo(f"创建监控目录: {self.monitor_dir}")
            except Exception as e:
                rospy.logerr(f"创建目录失败: {e}")
        
        # 记录已处理的文件及其修改时间
        self.processed_files = {}
        
        # 创建状态发布器
        self.status_pub = rospy.Publisher('~status', String, queue_size=10)
        
        # 初始扫描目录中的YAML文件
        self.scan_existing_files()
    
    def scan_existing_files(self):
        """扫描目录中现有的YAML文件并处理"""
        if not os.path.exists(self.monitor_dir):
            return
            
        rospy.loginfo("扫描现有地图文件...")
        for filename in os.listdir(self.monitor_dir):
            if filename.endswith('.yaml'):
                filepath = os.path.join(self.monitor_dir, filename)
                self.process_yaml_file(filepath)
    
    def on_created(self, event):
        """文件创建事件处理"""
        if not event.is_directory and event.src_path.endswith('.yaml'):
            rospy.loginfo(f"检测到新建地图文件: {event.src_path}")
            # 等待文件写入完成
            time.sleep(1)
            self.process_yaml_file(event.src_path)
    
    def on_modified(self, event):
        """文件修改事件处理"""
        if not event.is_directory and event.src_path.endswith('.yaml'):
            # 检查是否已处理过该文件的当前版本
            mtime = os.path.getmtime(event.src_path)
            if event.src_path in self.processed_files and self.processed_files[event.src_path] >= mtime:
                return
                
            rospy.loginfo(f"检测到地图文件更新: {event.src_path}")
            # 等待文件写入完成
            time.sleep(1)
            self.process_yaml_file(event.src_path)
    
    def process_yaml_file(self, yaml_path):
        """处理YAML文件，修正NaN值"""
        try:
            # 检查文件是否存在
            if not os.path.isfile(yaml_path):
                return
                
            # 读取文件内容
            with open(yaml_path, 'r') as f:
                content = f.read()
            
            # 检查是否包含NaN值
            pattern = r'origin:\s*\[(.*?),\s*(.*?),\s*(-?nan)\s*\]'
            if re.search(pattern, content):
                rospy.loginfo(f"修正文件中的NaN值: {yaml_path}")
                new_content = re.sub(pattern, r'origin: [\1, \2, 0.0]', content)
                
                # 写回文件
                with open(yaml_path, 'w') as f:
                    f.write(new_content)
                    
                status_msg = f"成功修正地图文件: {os.path.basename(yaml_path)}"
                rospy.loginfo(status_msg)
                self.status_pub.publish(status_msg)
            else:
                status_msg = f"地图文件无需修正: {os.path.basename(yaml_path)}"
                rospy.loginfo(status_msg)
                self.status_pub.publish(status_msg)
            
            # 记录处理时间
            self.processed_files[yaml_path] = os.path.getmtime(yaml_path)
            
        except Exception as e:
            error_msg = f"处理YAML文件出错: {e}"
            rospy.logerr(error_msg)
            self.status_pub.publish(f"错误: {error_msg}")

def main():
    """主函数"""
    rospy.init_node('map_yaml_monitor', anonymous=True)
    
    # 获取监控目录参数
    monitor_dir = rospy.get_param('~monitor_dir', None)
    
    # 创建事件处理器
    event_handler = MapYamlHandler(monitor_dir)
    
    # 创建观察者
    observer = Observer()
    observer.schedule(event_handler, event_handler.monitor_dir, recursive=False)
    observer.start()
    
    rospy.loginfo("地图YAML监控器已启动")
    event_handler.status_pub.publish("地图YAML监控器已启动，等待地图文件...")
    
    try:
        # 保持节点运行
        rospy.spin()
    except KeyboardInterrupt:
        observer.stop()
    
    observer.join()
    rospy.loginfo("地图YAML监控器已停止")

if __name__ == '__main__':
    main() 