#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
from nav_msgs.srv import GetMap
import yaml

def save_map(output_path, filename):
    rospy.init_node('save_projected_map_node')

    rospy.loginfo("Waiting for /projected_map service...")
    rospy.wait_for_service('/projected_map')

    try:
        get_map = rospy.ServiceProxy('/projected_map', GetMap)
        response = get_map()

        rospy.loginfo("Got map! Size: %d x %d", response.map.info.width, response.map.info.height)

        # 转换为numpy数组
        map_data = np.array(response.map.data, dtype=np.int8).reshape(
            (response.map.info.height, response.map.info.width)
        )

        # 转换为图像格式 (0=occupied=黑色, 255=free=白色, 127=unknown=灰色)
        map_img = np.zeros((response.map.info.height, response.map.info.width), dtype=np.uint8)
        for i in range(len(response.map.data)):
            val = response.map.data[i]
            if val == 100:  # occupied
                map_img.flat[i] = 0
            elif val == 0:  # free
                map_img.flat[i] = 255
            else:  # unknown
                map_img.flat[i] = 127

        # 保存PGM
        pgm_path = f"{output_path}/{filename}.pgm"
        cv2.imwrite(pgm_path, map_img)
        rospy.loginfo("Saved PGM to: %s", pgm_path)

        # 保存YAML
        yaml_path = f"{output_path}/{filename}.yaml"
        yaml_data = {
            'image': f"{filename}.pgm",
            'resolution': response.map.info.resolution,
            'origin': [
                response.map.info.origin.position.x,
                response.map.info.origin.position.y,
                response.map.info.origin.position.z
            ],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.196
        }

        with open(yaml_path, 'w') as f:
            yaml.dump(yaml_data, f, default_flow_style=False)

        rospy.loginfo("Saved YAML to: %s", yaml_path)

    except rospy.ServiceException as e:
        rospy.logerr("Service call failed: %s", e)

if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--output_path', default='.')
    parser.add_argument('--filename', default='map')
    args = parser.parse_args()

    save_map(args.output_path, args.filename)