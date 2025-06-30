#include "kuavo_nav_demo/angle_filter.h"

namespace kuavo_nav_demo {

AngleFilter::AngleFilter() : nh_("~"), listener_(tf_buffer_)
{
    nh_.param("min_angle_deg", min_angle_deg_, -180.0);
    nh_.param("max_angle_deg", max_angle_deg_, 180.0);
    nh_.param("use_angle_filter", use_angle_filter_, true);
    nh_.param("invert_filter", invert_filter_, false);
    nh_.param("use_tf_transform", use_tf_transform_, false);
    nh_.param("target_frame", target_frame_, std::string(""));
    nh_.param("source_frame", source_frame_, std::string(""));
    nh_.param("use_voxel_filter", use_voxel_filter_, false);
    nh_.param("voxel_size", voxel_size_, 0.1);
    nh_.param("use_height_filter", use_height_filter_, false);
    nh_.param("min_height", min_height_, -1e6);
    nh_.param("max_height", max_height_, 1e6);
    nh_.param("use_distance_filter", use_distance_filter_, false);
    nh_.param("min_distance", min_distance_, 0.0);
    nh_.param("max_distance", max_distance_, 1e6);
    nh_.param("use_timestamp_alignment", use_timestamp_alignment_, true);
    nh_.param("timestamp_offset_ms", timestamp_offset_ms_, 0.0);

    cloud_sub_ = nh_.subscribe("cloud_in", 1, &AngleFilter::cloudCallback, this);
    filtered_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("filtered_cloud", 1);
    removed_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("removed_cloud", 1);

    total_points_ = 0;
    filtered_points_ = 0;
    removed_points_ = 0;
    last_stats_time_ = ros::Time::now();

    ROS_INFO("=== Angle Filter Node ===");
    ROS_INFO("Angle range: [%.1f, %.1f] deg", min_angle_deg_, max_angle_deg_);
    ROS_INFO("Use angle filter: %s", use_angle_filter_ ? "true" : "false");
    ROS_INFO("Invert filter: %s", invert_filter_ ? "true" : "false");
    ROS_INFO("Use voxel filter: %s, voxel size: %.2f", use_voxel_filter_ ? "true" : "false", voxel_size_);
    ROS_INFO("Use height filter: %s, height range: [%.2f, %.2f]", use_height_filter_ ? "true" : "false", min_height_, max_height_);
    ROS_INFO("Use distance filter: %s, distance range: [%.2f, %.2f]", use_distance_filter_ ? "true" : "false", min_distance_, max_distance_);
    ROS_INFO("Use timestamp alignment: %s, offset: %.2f ms", use_timestamp_alignment_ ? "true" : "false", timestamp_offset_ms_);
}

void AngleFilter::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg)
{
    PointCloudPtr input_cloud(new PointCloud);
    
    try {
        // 处理可能缺少字段的点云
        pcl::PCLPointCloud2 pcl_pc2;
        pcl_conversions::toPCL(*msg, pcl_pc2);
        
        // 检查是否有intensity字段
        bool has_intensity = false;
        bool has_time = false;
        bool has_ring = false;
        
        for (const auto& field : pcl_pc2.fields) {
            if (field.name == "intensity") has_intensity = true;
            if (field.name == "time") has_time = true;
            if (field.name == "ring") has_ring = true;
        }
        
        // 创建临时点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromPCLPointCloud2(pcl_pc2, *temp_cloud);
        
        // 转换到我们的PointType格式
        input_cloud->points.resize(temp_cloud->points.size());
        input_cloud->width = temp_cloud->width;
        input_cloud->height = temp_cloud->height;
        
        for (size_t i = 0; i < temp_cloud->points.size(); i++) {
            input_cloud->points[i].x = temp_cloud->points[i].x;
            input_cloud->points[i].y = temp_cloud->points[i].y;
            input_cloud->points[i].z = temp_cloud->points[i].z;
            
            // 设置默认值
            input_cloud->points[i].intensity = 0.0;
            input_cloud->points[i].normal_x = 0.0;
            input_cloud->points[i].normal_y = 0.0;
            input_cloud->points[i].normal_z = 0.0;
            input_cloud->points[i].curvature = 0.0; // curvature用于存储time
        }
        
        // 如果有intensity字段，尝试复制
        if (has_intensity) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr intensity_cloud(new pcl::PointCloud<pcl::PointXYZI>);
            pcl::fromPCLPointCloud2(pcl_pc2, *intensity_cloud);
            
            for (size_t i = 0; i < input_cloud->points.size(); i++) {
                input_cloud->points[i].intensity = intensity_cloud->points[i].intensity;
            }
        }
        
        // 如果有time字段，尝试复制到curvature
        if (has_time) {
            // 假设time字段在PCLPointCloud2中的索引
            int time_field_idx = -1;
            for (size_t i = 0; i < pcl_pc2.fields.size(); i++) {
                if (pcl_pc2.fields[i].name == "time") {
                    time_field_idx = i;
                    break;
                }
            }
            
            if (time_field_idx >= 0) {
                // 直接从PCLPointCloud2数据中提取time字段
                for (size_t i = 0; i < input_cloud->points.size(); i++) {
                    size_t offset = pcl_pc2.fields[time_field_idx].offset + i * pcl_pc2.point_step;
                    float time_value;
                    memcpy(&time_value, &pcl_pc2.data[offset], sizeof(float));
                    
                    // 应用时间戳对齐偏移
                    if (use_timestamp_alignment_) {
                        time_value += timestamp_offset_ms_ / 1000.0f; // 转换为秒
                    }
                    
                    input_cloud->points[i].curvature = time_value; // 使用curvature存储time
                }
            }
        } else if (use_timestamp_alignment_) {
            // 如果没有time字段但需要时间戳对齐，创建一个合成的时间戳
            // 基于点云的时间戳和点在点云中的位置
            double base_time = msg->header.stamp.toSec();
            double point_interval = 0.0001; // 假设点之间的时间间隔为0.1ms
            
            for (size_t i = 0; i < input_cloud->points.size(); i++) {
                // 为每个点创建一个合成的时间戳
                float synth_time = i * point_interval + timestamp_offset_ms_ / 1000.0f;
                input_cloud->points[i].curvature = synth_time;
            }
            
            ROS_WARN_ONCE("No time field found in point cloud. Creating synthetic timestamps.");
        }
        
        // 如果有ring字段，尝试复制到normal_z (作为临时存储)
        if (has_ring) {
            int ring_field_idx = -1;
            for (size_t i = 0; i < pcl_pc2.fields.size(); i++) {
                if (pcl_pc2.fields[i].name == "ring") {
                    ring_field_idx = i;
                    break;
                }
            }
            
            if (ring_field_idx >= 0) {
                for (size_t i = 0; i < input_cloud->points.size(); i++) {
                    size_t offset = pcl_pc2.fields[ring_field_idx].offset + i * pcl_pc2.point_step;
                    uint16_t ring_value;
                    memcpy(&ring_value, &pcl_pc2.data[offset], sizeof(uint16_t));
                    input_cloud->points[i].normal_z = ring_value; // 临时存储ring信息
                }
            }
        }
    }
    catch (const std::exception& e) {
        ROS_ERROR("Error converting point cloud: %s", e.what());
        return;
    }

    // 可选体素滤波
    if (use_voxel_filter_ && voxel_size_ > 0) {
        PointCloudPtr voxel_cloud(new PointCloud);
        pcl::VoxelGrid<PointType> voxel_filter;
        voxel_filter.setInputCloud(input_cloud);
        voxel_filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
        voxel_filter.filter(*voxel_cloud);
        input_cloud = voxel_cloud;
    }

    // 可选TF变换
    if (use_tf_transform_ && !target_frame_.empty() && !source_frame_.empty()) {
        try {
            geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform(target_frame_, source_frame_, ros::Time(0), ros::Duration(0.1));
            Eigen::Matrix4f mat = tf2::transformToEigen(transform.transform).matrix().cast<float>();
            pcl::transformPointCloud(*input_cloud, *input_cloud, mat);
        } catch (tf2::TransformException &ex) {
            ROS_WARN("TF transform failed: %s", ex.what());
        }
    }

    PointCloudPtr filtered_cloud(new PointCloud);
    filterByAngle(input_cloud, filtered_cloud);

    // 统计信息
    total_points_ += input_cloud->size();
    filtered_points_ += filtered_cloud->size();
    removed_points_ += input_cloud->size() - filtered_cloud->size();
    if ((ros::Time::now() - last_stats_time_).toSec() > 5.0) {
        ROS_INFO("[AngleFilter] Total: %d, Filtered: %d, Removed: %d", total_points_, filtered_points_, removed_points_);
        total_points_ = filtered_points_ = removed_points_ = 0;
        last_stats_time_ = ros::Time::now();
    }

    // 发布
    sensor_msgs::PointCloud2 filtered_msg;
    pcl::toROSMsg(*filtered_cloud, filtered_msg);
    filtered_msg.header = msg->header;
    filtered_cloud_pub_.publish(filtered_msg);

    // 发布被移除的点
    PointCloudPtr removed_cloud(new PointCloud);
    for (const auto &pt : input_cloud->points) {
        double angle = calculateAngle(pt.x, pt.y);
        bool in_range = isAngleInRange(angle);
        if (invert_filter_ ? in_range : !in_range) {
            if (use_height_filter_ && (pt.z < min_height_ || pt.z > max_height_)) continue;
            double dist = sqrt(pt.x * pt.x + pt.y * pt.y);
            if (use_distance_filter_ && (dist < min_distance_ || dist > max_distance_)) continue;
            removed_cloud->points.push_back(pt);
        }
    }
    removed_cloud->width = removed_cloud->points.size();
    removed_cloud->height = 1;
    removed_cloud->is_dense = false;
    sensor_msgs::PointCloud2 removed_msg;
    pcl::toROSMsg(*removed_cloud, removed_msg);
    removed_msg.header = msg->header;
    removed_cloud_pub_.publish(removed_msg);
}

void AngleFilter::filterByAngle(const PointCloudPtr &input_cloud, PointCloudPtr &filtered_cloud)
{
    filtered_cloud->points.clear();
    for (const auto &pt : input_cloud->points) {
        double angle = calculateAngle(pt.x, pt.y);
        bool in_range = isAngleInRange(angle);
        if (invert_filter_ ? !in_range : in_range) {
            if (use_height_filter_ && (pt.z < min_height_ || pt.z > max_height_)) continue;
            double dist = sqrt(pt.x * pt.x + pt.y * pt.y);
            if (use_distance_filter_ && (dist < min_distance_ || dist > max_distance_)) continue;
            filtered_cloud->points.push_back(pt);
        }
    }
    filtered_cloud->width = filtered_cloud->points.size();
    filtered_cloud->height = 1;
    filtered_cloud->is_dense = false;
}

double AngleFilter::calculateAngle(double x, double y)
{
    return normalizeAngle(atan2(y, x) * 180.0 / M_PI);
}

double AngleFilter::normalizeAngle(double angle)
{
    while (angle > 180.0) angle -= 360.0;
    while (angle < -180.0) angle += 360.0;
    return angle;
}

bool AngleFilter::isAngleInRange(double angle)
{
    if (!use_angle_filter_) return true;
    if (min_angle_deg_ <= max_angle_deg_)
        return angle >= min_angle_deg_ && angle <= max_angle_deg_;
    else // 支持跨越-180/180的情况
        return (angle >= min_angle_deg_ && angle <= 180.0) || (angle >= -180.0 && angle <= max_angle_deg_);
}

} // namespace kuavo_nav_demo

int main(int argc, char** argv)
{
    ros::init(argc, argv, "angle_filter");
    kuavo_nav_demo::AngleFilter filter;
    ros::spin();
    return 0;
}
