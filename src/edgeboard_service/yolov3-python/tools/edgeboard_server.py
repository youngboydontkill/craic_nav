#!/usr/bin/env python

from __future__ import print_function
from edgeboard_service.srv import EbMessage,EbMessageResponse #注意是功能包名.srv

import rospy
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge, CvBridgeError

import json
import os
import argparse
import sys
import yaml
import numpy as np
import warnings
#import cv2
warnings.filterwarnings("ignore")

parent_path = os.path.abspath(os.path.join(__file__, *([".."] * 2)))
sys.path.insert(0, parent_path)
from yolo import YoloV3, vis, labels

# 定义全局变量 在话题回调函数判断是否有未处理的服务请求
yolo_result_flag=0

# 解析命令行参数，配置模型参数和优化器等参数
def argsparser():
    """
    解析命令行参数，配置模型参数和优化器等参数
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=str,
        default="./model/config.json",
        help=("path of deploy config.json"),
    )
    parser.add_argument(
        "--infer_yml",
        type=str,
        default="./model/infer_cfg.yml",
        help=("path of infer_cfg.yml"),
    )
    parser.add_argument(
        "--visualize", action="store_true", help="whether to visualize."
    )
    parser.add_argument(
        "--with_profile", action="store_true", help="whether to predict with profile."
    )
    return parser

# 获取检测结果（带坐标，打印到终端）
def labels_and_xy(results, threshold=0.3):
    for i in range(0, len(results), 6):
        label = int(results[i])
        score = results[i + 1]
        if score < threshold:
            continue
        #xmin+xmax
        xmid = (int(results[i + 2])+int(results[i + 4]))/2
        #ymin+ymax
        ymid = (int(results[i + 3])+int(results[i + 5]))/2

        rospy.loginfo(str(labels[label]) + " " + str(score)[:4] + " " + str(xmid)[:3] + " " + str(ymid)[:3])

# 获取检测结果（不带坐标，将信息整合成字符串发给上位机）
# 注：经多次测试，模型的result会将同类检测结果逐个输出后再输出其他类检测结果
# 依靠这个特性进行处理，可以有效减轻算法时空间复杂度
def get_str_results(results, threshold=0.3):
    str_results=""
    label_last = -1
    # 标志位 第几个标签
    count_flag = 0
    # 十行两列数组 即最多保存十类检测结果
    num_results = np.zeros((11,2))
    # 第一次循环 收集标签和对应数量
    for i in range(0, len(results), 6):
        label = int(results[i])
        score = results[i + 1]
        # 置信度过低时忽略
        if score < threshold:
            continue
        # 保存本次结果
        if label==label_last:
            num_results[count_flag][1]+=1
        else :
            label_last=label
            count_flag+=1
            num_results[count_flag][0]=label
            #print(label)
            num_results[count_flag][1]+=1
    # 第二次循环 将结果整合成一个字符串
    for i in range(1,count_flag+1):
        str_results += str(int(num_results[i][0])) + " " + str(int(num_results[i][1])) + " "
    
    return str_results


def main(args):
    # 模型参数 使用默认配置即可
    config = args.config
    assert os.path.exists(config), "deploy_config does not exist."
    
    infer_yml = args.infer_yml
    assert os.path.exists(infer_yml), "infer_yml does not exist."
    with open(infer_yml, "r") as f:
        infer_yml = yaml.safe_load(f)
    
    # 参数配置
    detector = YoloV3(config, infer_yml)
    with_profile = args.with_profile
    visualize = args.visualize

    bridge = CvBridge()
    
    # 话题回调函数
    def image_callback(msg):
        try:
            # 将ROS图像消息转换为OpenCV格式
            cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: {0}".format(e))
        
        # 处理图像
        if with_profile:
            results = detector.predict_profile(cv_image)
            print("total time: ", detector.total_time)
            labels_and_xy(results)
        else:
            results = detector.predict_image(cv_image)
        # 处理后的图像
        render_img = vis(cv_image, results)
        # 显示图像 
        if visualize:
            cv2.imshow("Camera Image", render_img)
        # 发布话题
        image_pub.publish(bridge.cv2_to_imgmsg(render_img, "bgr8")) #发布消息
        # 服务处理
        global yolo_result_flag
        if yolo_result_flag == 1:
            yolo_result_flag = 0
            my_result = get_str_results(results)
            print("Return result:", my_result )
            EbMessageResponse( my_result )
        # 结束
        rospy.loginfo("test success")
        cv2.waitKey(1)
    
    # 服务回调函数
    def handle_edgeboard_yolo(req):
        print("Accept config:",req.config)
        global yolo_result_flag
        yolo_result_flag = 1
    
    # 启动ros结点 启动服务
    rospy.init_node('edgeboard_server', anonymous=True)
    s = rospy.Service('edgeboard_yolo', EbMessage, handle_edgeboard_yolo)
    print("Ready to edgeboard yolo.")

    #rospy.Subscriber("/usb_cam/image_raw", Image, image_callback)
    rospy.Subscriber("/camera/color/image_raw", Image, image_callback)
    image_pub=rospy.Publisher('/image_view/image_raw', Image, queue_size = 1)
    # 保持节点运行
    rospy.spin()

if __name__ == "__main__":
    parser = argsparser()
    args = parser.parse_args()
    main(args)
