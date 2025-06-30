#ifndef KUAVO_NAV_DEMO_ANGLE_FILTER_H
#define KUAVO_NAV_DEMO_ANGLE_FILTER_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.h>
#include <Eigen/Dense>
#include <omp.h>
#include <pcl_ros/transforms.h>
#include <cmath>

namespace kuavo_nav_demo {

class AngleFilter
{
public:
    typedef pcl::PointXYZINormal PointType;
    typedef pcl::PointCloud<PointType> PointCloud;
    typedef pcl::PointCloud<PointType>::Ptr PointCloudPtr;

    AngleFilter();
    ~AngleFilter() = default;

private:
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg);
    
    // 角度过滤函数
    void filterByAngle(const PointCloudPtr &input_cloud, PointCloudPtr &filtered_cloud);
    
    // 计算点到原点的角度
    double calculateAngle(double x, double y);
    
    // 角度归一化到[-180, 180]度
    double normalizeAngle(double angle);
    
    // 检查角度是否在指定范围内
    bool isAngleInRange(double angle);

private:
    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher filtered_cloud_pub_;
    ros::Publisher removed_cloud_pub_;
    
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    
    // 角度过滤参数
    double min_angle_deg_;        // 最小角度（度）
    double max_angle_deg_;        // 最大角度（度）
    bool use_angle_filter_;       // 是否启用角度过滤
    bool invert_filter_;          // 是否反转过滤（保留被过滤的点）
    
    // 坐标系转换参数
    bool use_tf_transform_;       // 是否使用TF变换
    std::string target_frame_;    // 目标坐标系
    std::string source_frame_;    // 源坐标系
    
    // 体素滤波参数
    bool use_voxel_filter_;       // 是否使用体素滤波
    double voxel_size_;           // 体素大小
    
    // 高度过滤参数
    bool use_height_filter_;      // 是否使用高度过滤
    double min_height_;           // 最小高度
    double max_height_;           // 最大高度
    
    // 距离过滤参数
    bool use_distance_filter_;    // 是否使用距离过滤
    double min_distance_;         // 最小距离
    double max_distance_;         // 最大距离
    
    // 时间戳对齐参数
    bool use_timestamp_alignment_;
    double timestamp_offset_ms_;
    
    // 统计信息
    int total_points_;
    int filtered_points_;
    int removed_points_;
    ros::Time last_stats_time_;
};

} // namespace kuavo_nav_demo

#endif // KUAVO_NAV_DEMO_ANGLE_FILTER_H