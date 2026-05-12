#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import sys
import struct
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import Header

def read_pcd_binary(pcd_path):
    """读取二进制PCD文件"""
    with open(pcd_path, 'rb') as f:
        # 读取头
        header = {}
        data_start = 0

        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            if not line:
                break
            if line.startswith('DATA'):
                data_start = f.tell()
                header['DATA'] = line.split()[1]
                break

            if '#' in line:
                line = line[:line.index('#')]
            parts = line.split()
            if len(parts) >= 2:
                header[parts[0]] = parts[1]

        # 读取字段信息
        fields = []
        field_sizes = []
        if 'FIELDS' in header:
            field_names = header['FIELDS'].split()
            if 'SIZE' in header:
                field_sizes = [int(x) for x in header['SIZE'].split()]

        # 查找xyz字段索引
        x_idx = field_names.index('x') if 'x' in field_names else -1
        y_idx = field_names.index('y') if 'y' in field_names else -1
        z_idx = field_names.index('z') if 'z' in field_names else -1

        if x_idx < 0 or y_idx < 0 or z_idx < 0:
            raise ValueError("PCD file must contain x, y, z fields")

        # 计算点大小
        point_size = sum(field_sizes)

        # 读取点数据
        points = []
        num_points = int(header.get('POINTS', 0))

        if header.get('DATA') == 'binary':
            remaining = num_points * point_size
            data = f.read(remaining)

            for i in range(num_points):
                offset = i * point_size
                # 读取xyz (假设float32)
                x = struct.unpack('f', data[offset + x_idx * 4:offset + (x_idx + 1) * 4])[0]
                y = struct.unpack('f', data[offset + y_idx * 4:offset + (y_idx + 1) * 4])[0]
                z = struct.unpack('f', data[offset + z_idx * 4:offset + (z_idx + 1) * 4])[0]
                points.append([x, y, z])

        return np.array(points, dtype=np.float32)

def read_pcd_with_pcl(pcd_path):
    """使用PCL库读取PCD文件"""
    try:
        import pcl
        cloud = pcl.load(pcd_path)
        return cloud.to_array().astype(np.float32)
    except ImportError:
        return None

def publish_pcd_with_timestamp(pcd_path, frame_id, rate=0.5):
    # 读取PCD文件
    rospy.loginfo("Loading PCD file: %s", pcd_path)

    # 尝试用PCL库读取
    points = read_pcd_with_pcl(pcd_path)

    if points is None:
        rospy.loginfo("PCL library not available, trying manual read...")
        try:
            points = read_pcd_binary(pcd_path)
        except Exception as e:
            rospy.logerr("Failed to read PCD file: %s", e)
            return

    rospy.loginfo("Loaded %d points", len(points))

    if len(points) == 0:
        rospy.logerr("No points loaded!")
        return

    # 只取xyz列（可能有法向量等额外字段）
    if points.shape[1] > 3:
        points = points[:, :3]

    rospy.loginfo("XYZ range: X[%.2f, %.2f], Y[%.2f, %.2f], Z[%.2f, %.2f]",
                 points[:, 0].min(), points[:, 0].max(),
                 points[:, 1].min(), points[:, 1].max(),
                 points[:, 2].min(), points[:, 2].max())

    # 创建PointCloud2消息
    header = Header()
    header.frame_id = frame_id

    # 定义字段
    fields = [
        PointField('x', 0, PointField.FLOAT32, 1),
        PointField('y', 4, PointField.FLOAT32, 1),
        PointField('z', 8, PointField.FLOAT32, 1),
    ]

    # 创建点云数据
    cloud_msg = PointCloud2()
    cloud_msg.header = header
    cloud_msg.height = 1
    cloud_msg.width = len(points)
    cloud_msg.fields = fields
    cloud_msg.is_bigendian = False
    cloud_msg.point_step = 12  # 3 * float32
    cloud_msg.row_step = cloud_msg.point_step * cloud_msg.width
    cloud_msg.data = points.tobytes()
    cloud_msg.is_dense = False

    pub = rospy.Publisher('/cloud_registered_body', PointCloud2, queue_size=1, latch=True)

    # 先发布一次（latch）
    cloud_msg.header.stamp = rospy.Time.now()
    pub.publish(cloud_msg)
    rospy.loginfo("Initial publish: %d points at time %s", len(points), cloud_msg.header.stamp)

    # 持续发布
    r = rospy.Rate(rate)
    count = 0
    while not rospy.is_shutdown():
        cloud_msg.header.stamp = rospy.Time.now()
        pub.publish(cloud_msg)
        count += 1
        if count % 10 == 0:
            rospy.loginfo("Published %d times", count)
        r.sleep()

if __name__ == '__main__':
    # 从命令行参数解析，跳过ROS的参数
    pcd_path = None
    frame_id = 'camera_init'
    rate = 0.5

    i = 1
    while i < len(sys.argv):
        arg = sys.argv[i]
        if arg == '--pcd_path' and i + 1 < len(sys.argv):
            pcd_path = sys.argv[i + 1]
            i += 2
        elif arg == '--frame_id' and i + 1 < len(sys.argv):
            frame_id = sys.argv[i + 1]
            i += 2
        elif arg == '--rate' and i + 1 < len(sys.argv):
            rate = float(sys.argv[i + 1])
            i += 2
        elif arg.startswith('__'):
            i += 1
        else:
            i += 1

    if pcd_path is None:
        rospy.logerr("--pcd_path is required!")
        sys.exit(1)

    rospy.init_node('pcd_publisher_node', anonymous=True)

    try:
        publish_pcd_with_timestamp(pcd_path, frame_id, rate)
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr("Error: %s", e)