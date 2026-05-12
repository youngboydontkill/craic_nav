#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PCD到PGM地图转换脚本（稳健版本）

使用pclpy读取PCD文件并生成2D栅格地图(PGM + YAML)
"""

import os
import sys
import argparse
import struct
import numpy as np
import yaml

def read_pcd_file_simple(pcd_file):
    """
    读取PCD文件（简单版本）

    支持ASCII和二进制格式，自动检测
    """
    print(f"读取PCD文件: {pcd_file}")

    points = []
    header = {}

    # 首先以二进制模式读取头信息
    with open(pcd_file, 'rb') as f:
        header_data = b''
        while True:
            line = f.readline()
            if not line:
                break
            try:
                line_str = line.decode('ascii').strip()
            except UnicodeDecodeError:
                # 无法解码，尝试utf-8
                line_str = line.decode('utf-8', errors='ignore').strip()

            if not line_str:
                continue

            header_data += line
            if line_str.startswith('DATA'):
                data_type = line_str.split()[1].strip().lower()
                break

            # 解析头部信息
            if line_str.startswith('FIELDS'):
                header['FIELDS'] = line_str.split()[1:]
            elif line_str.startswith('SIZE'):
                header['SIZE'] = [int(x) for x in line_str.split()[1:]]
            elif line_str.startswith('TYPE'):
                header['TYPE'] = line_str.split()[1:]
            elif line_str.startswith('COUNT'):
                header['COUNT'] = [int(x) for x in line_str.split()[1:]]
            elif line_str.startswith('WIDTH'):
                header['WIDTH'] = int(line_str.split()[1])
            elif line_str.startswith('HEIGHT'):
                header['HEIGHT'] = int(line_str.split()[1])
            elif line_str.startswith('POINTS'):
                header['POINTS'] = int(line_str.split()[1])

        # 解析字段
        fields = header.get('FIELDS', [])
        sizes = header.get('SIZE', [4, 4, 4, 4])
        types = header.get('TYPE', ['F', 'F', 'F', 'F'])
        counts = header.get('COUNT', [1, 1, 1, 1])
        num_points = header.get('POINTS', 0)

        print(f"PCD信息: {num_points}点, 字段: {fields}, 大小: {sizes}, 类型: {types}")

        if data_type == 'binary':
            # 计算每点的字节数
            point_size = sum(sizes) if len(sizes) > 0 else 16

            # 查找x,y,z字段的索引
            x_idx = fields.index('x') if 'x' in fields else 0
            y_idx = fields.index('y') if 'y' in fields else 1
            z_idx = fields.index('z') if 'z' in fields else 2

            print(f"x字段索引: {x_idx}, y字段索引: {y_idx}, z字段索引: {z_idx}")

            # 读取二进制数据
            data = f.read()

            # 检查数据长度
            expected_size = num_points * point_size
            if len(data) < expected_size:
                print(f"警告: 数据长度不足。期望 {expected_size} 字节，实际 {len(data)} 字节")

            # 计算每点的所有字段数据
            type_str = ''
            for s, t, c in zip(sizes, types, counts):
                type_char = t.lower() if t in ['F', 'I', 'U'] else t.lower()
                type_str += type_char * c

            point_fmt = '<' + type_str

            # 尝试解析
            try:
                values = struct.iter_unpack(point_fmt, data[:expected_size])
            except struct.error as e:
                print(f"结构体解析失败: {e}")
                print(f"尝试使用默认4个float32格式...")
                point_fmt = '<' + 'f' * (num_points * 4)
                values = struct.iter_unpack(point_fmt, data[:num_points * 16])

            # 提取点
            # values是所有点的所有字段值的扁平序列
            values = struct.iter_unpack(point_fmt, data[:expected_size])

            # 计算每个点的字段数量
            fields_per_point = sum(counts)

            for i in range(num_points):
                # 计算当前点在values中的起始索引
                start_idx = i * fields_per_point
                x = values[start_idx + x_idx]
                y = values[start_idx + y_idx]
                z = values[start_idx + z_idx]
                points.append([x, y, z])

            points = np.array(points)

        else:
            # ASCII格式，需要重新以文本模式读取
            f.close()
            with open(pcd_file, 'r') as f:
                # 跳过头部分
                line = f.readline()
                while line and not line.startswith('DATA'):
                    line = f.readline()

                if line:
                    # 读取数据
                    for line in f:
                        if line.strip():
                            parts = line.strip().split()
                            if len(parts) >= 3:
                                try:
                                    x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                                    points.append([x, y, z])
                                except ValueError:
                                    continue

            points = np.array(points)

    return points, header

def pcd_to_pgm(pcd_file, output_dir, map_name="map", resolution=0.05, z_min=-0.5, z_max=2.0):
    """
    从PCD文件生成PGM地图
    """
    # 读取点云
    points, header = read_pcd_file_simple(pcd_file)

    if len(points) == 0:
        print("错误: PCD文件中没有点数据")
        return False

    print(f"成功读取 {len(points)} 个点")

    # 过滤高度范围
    z_filter = (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
    filtered_points = points[z_filter]

    print(f"高度过滤后: {len(filtered_points)} 个点")

    if len(filtered_points) == 0:
        print("警告: 高度过滤后没有点数据，使用原始点云")
        filtered_points = points

    # 计算边界
    x_min, y_min = filtered_points[:, 0].min(), filtered_points[:, 1].min()
    x_max, y_max = filtered_points[:, 0].max(), filtered_points[:, 1].max()

    # 扩展边界
    margin = 2.0
    x_min -= margin
    y_min -= margin
    x_max += margin
    y_max += margin

    print(f"地图边界: x=[{x_min:.2f}, {x_max:.2f}], y=[{y_min:.2f}, {y_max:.2f}]")

    # 计算栅格尺寸
    width = int(np.ceil((x_max - x_min) / resolution))
    height = int(np.ceil((y_max - y_min) / resolution))

    print(f"栅格尺寸: {width} x {height} ({width * resolution:.1f}m x {height * resolution:.1f}m)")

    # 创建2D栅格地图
    grid = np.zeros((height, width), dtype=np.int8)

    # 投影点云到2D栅格
    for point in filtered_points:
        gx = int(np.floor((point[0] - x_min) / resolution))
        gy = int(np.floor((point[1] - y_min) / resolution))

        if 0 <= gx < width and 0 <= gy < height:
            grid[gy, gx] = 100  # occupied

    # 统计
    occupied_count = np.sum(grid == 100)
    free_count = np.sum(grid == 0)
    print(f"占据栅格: {occupied_count}, 空闲栅格: {free_count}")

    # 生成PGM文件
    pgm_file = os.path.join(output_dir, f"{map_name}.pgm")

    # PGM格式: P5表示二进制灰度图
    # 值映射: 0=occupied(黑色), 254=free(白色), 205=unknown(灰色)
    pgm_data = np.zeros((height, width), dtype=np.uint8)
    pgm_data[grid == 100] = 0      # occupied
    pgm_data[grid == 0] = 254      # free

    # 写入PGM文件
    with open(pgm_file, 'wb') as f:
        f.write(f"P5\n{width} {height}\n255\n".encode('ascii'))
        pgm_data.tofile(f)

    print(f"保存PGM: {pgm_file}")

    # 生成YAML文件
    yaml_file = os.path.join(output_dir, f"{map_name}.yaml")

    yaml_data = {
        'image': f"{map_name}.pgm",
        'resolution': resolution,
        'origin': [x_min, y_min, 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196
    }

    with open(yaml_file, 'w') as f:
        yaml.dump(yaml_data, f, default_flow_style=False)

    print(f"保存YAML: {yaml_file}")
    print(f"原点: [{x_min:.6f}, {y_min:.6f}, 0.0]")

    return True

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='PCD到PGM地图转换')
    parser.add_argument('--pcd', required=True, help='PCD文件路径')
    parser.add_argument('--output', default='.', help='输出目录')
    parser.add_argument('--name', default='map', help='地图名称')
    parser.add_argument('--resolution', type=float, default=0.05, help='栅格分辨率(米)')
    parser.add_argument('--z-min', type=float, default=-0.5, help='最小高度(米)')
    parser.add_argument('--z-max', type=float, default=2.0, help='最大高度(米)')

    args = parser.parse_args()

    # 确保输出目录存在
    os.makedirs(args.output, exist_ok=True)

    # 转换
    success = pcd_to_pgm(args.pcd, args.output, args.name, args.resolution, args.z_min, args.z_max)

    if success:
        print("\n地图生成成功!")
        sys.exit(0)
    else:
        print("\n地图生成失败!")
        sys.exit(1)