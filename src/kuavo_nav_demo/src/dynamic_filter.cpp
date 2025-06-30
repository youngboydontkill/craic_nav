#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2/utils.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <omp.h>
#include "kuavo_nav_demo/dynamic_filter.h"

namespace kuavo_nav_demo {

DynamicPointcloudFilter::DynamicPointcloudFilter() : 
    nh_("~"), 
    listener_(tf_buffer_),
    cloud_sub_(nh_, "cloud", 10),
    odom_sub_(nh_, "odom", 10),
    sync_(sync_subs(10), cloud_sub_, odom_sub_)
{
    // 基本参数设置
    nh_.param("resolution", resolution_, 0.2);
    nh_.param("width", width_, 40.0);
    nh_.param("beam_num", beam_num_, 720);
    nh_.param("log_odds_increase", log_odds_increase_, 0.4);
    nh_.param("log_odds_decrease", log_odds_decrease_, 0.2);
    
    // 多级动态过滤参数
    nh_.param("dynamic_threshold", dynamic_threshold_, 0.2);
    nh_.param("semi_dynamic_threshold", semi_dynamic_threshold_, 0.4);
    
    // 聚类参数
    nh_.param("cluster_tolerance", cluster_tolerance_, 0.1);
    nh_.param("min_cluster_size", min_cluster_size_, 5);
    nh_.param("max_cluster_size", max_cluster_size_, 10000);
    nh_.param("dynamic_cluster_ratio", dynamic_cluster_ratio_, 0.7);
    nh_.param("use_clustering", use_clustering_, false);
    
    // 时间窗口平滑参数
    nh_.param("use_time_window_smooth", use_time_window_smooth_, true);
    nh_.param("history_size", history_size_, 5);

    // 计算栅格相关参数
    grid_width_ = width_ / resolution_;
    grid_num_ = grid_width_ * grid_width_;
    width_2_ = width_ / 2.0;
    grid_width_2_ = grid_width_ / 2.0;

    // 发布话题
    static_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("static_cloud", 1);
    dynamic_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("dynamic_cloud", 1);
    semi_dynamic_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("semi_dynamic_cloud", 1);

    // 注册回调函数
    sync_.registerCallback(boost::bind(&DynamicPointcloudFilter::callback, this, _1, _2));

    // 初始化栅格地图
    occupancy_grid_map_.resize(grid_num_);

    ROS_INFO("=== Dynamic Pointcloud Filter ===");
    ROS_INFO("Resolution: %f", resolution_);
    ROS_INFO("Width: %f", width_);
    ROS_INFO("Grid num: %d", grid_num_);
    ROS_INFO("Dynamic threshold: %f", dynamic_threshold_);
    ROS_INFO("Semi-dynamic threshold: %f", semi_dynamic_threshold_);
    ROS_INFO("Use clustering: %s", use_clustering_ ? "true" : "false");
    ROS_INFO("Use time window smooth: %s", use_time_window_smooth_ ? "true" : "false");
    ROS_INFO("History size: %d", history_size_);
}

void DynamicPointcloudFilter::callback(const sensor_msgs::PointCloud2ConstPtr &msg_cloud, 
                    const nav_msgs::OdometryConstPtr &msg_odom)
{
    ROS_INFO_ONCE("Processing pointcloud...");
    
    // 转换点云格式
    PointCloudPtr cloud(new PointCloud);
    pcl::fromROSMsg(*msg_cloud, *cloud);
    
    // 获取当前位姿
    Eigen::Vector2d current_position(msg_odom->pose.pose.position.x, 
                                      msg_odom->pose.pose.position.y);
    double current_yaw = tf2::getYaw(msg_odom->pose.pose.orientation);
    
    // 首次运行时初始化上一帧位姿
    if (!initialized_)
    {
        last_position_ = current_position;
        last_yaw_ = current_yaw;
        initialized_ = true;
        return;
    }
    
    // 计算位姿差异
    Eigen::Vector2d diff_pos = Eigen::Rotation2Dd(-last_yaw_).toRotationMatrix() * 
                                (current_position - last_position_);
                                
    double diff_yaw = current_yaw - last_yaw_;
    diff_yaw = atan2(sin(diff_yaw), cos(diff_yaw));
    
    // 变换栅格地图
    transform_occupancy_grid_map(-diff_pos, -diff_yaw, occupancy_grid_map_);
    
    // 将点云输入到栅格地图
    input_cloud_to_occupancy_grid_map(cloud);
    
    // 点云分割
    if (use_clustering_) {
        // 使用聚类方法过滤
        PointCloudPtr dynamic_cloud(new PointCloud);
        PointCloudPtr static_cloud(new PointCloud);
        
        process_with_clustering(cloud, dynamic_cloud, static_cloud);
        
        // 发布结果
        sensor_msgs::PointCloud2 dynamic_msg, static_msg;
        pcl::toROSMsg(*dynamic_cloud, dynamic_msg);
        pcl::toROSMsg(*static_cloud, static_msg);
        
        dynamic_msg.header = msg_cloud->header;
        static_msg.header = msg_cloud->header;
        
        dynamic_cloud_pub_.publish(dynamic_msg);
        static_cloud_pub_.publish(static_msg);
    } else {
        // 使用普通多级方法过滤
        PointCloudPtr dynamic_cloud(new PointCloud);
        PointCloudPtr semi_dynamic_cloud(new PointCloud);
        PointCloudPtr static_cloud(new PointCloud);
        
        divide_cloud(cloud, dynamic_cloud, semi_dynamic_cloud, static_cloud);
        
        // 发布结果
        sensor_msgs::PointCloud2 dynamic_msg, semi_dynamic_msg, static_msg;
        pcl::toROSMsg(*dynamic_cloud, dynamic_msg);
        pcl::toROSMsg(*semi_dynamic_cloud, semi_dynamic_msg);
        pcl::toROSMsg(*static_cloud, static_msg);
        
        dynamic_msg.header = msg_cloud->header;
        semi_dynamic_msg.header = msg_cloud->header;
        static_msg.header = msg_cloud->header;
        
        dynamic_cloud_pub_.publish(dynamic_msg);
        semi_dynamic_cloud_pub_.publish(semi_dynamic_msg);
        static_cloud_pub_.publish(static_msg);
    }
    
    // 更新位姿记录
    last_position_ = current_position;
    last_yaw_ = current_yaw;
    
    // 保存历史地图用于时间窗口平滑
    if (use_time_window_smooth_) {
        if (history_maps_.size() >= history_size_) {
            history_maps_.erase(history_maps_.begin());
        }
        history_maps_.push_back(occupancy_grid_map_);
    }
}

void DynamicPointcloudFilter::input_cloud_to_occupancy_grid_map(const PointCloudPtr &cloud)
{
    std::vector<double> beam_list(beam_num_, sqrt(2) * width_2_);
    const double beam_angle_resolution = 2.0 * M_PI / (double)beam_num_;
    
    std::vector<bool> obstacle_indices(grid_num_, false);
    
    int cloud_size = cloud->points.size();
    
    // OpenMP并行处理点云
    #pragma omp parallel
    {
        // 创建私有副本，避免数据竞争
        std::vector<double> private_beam_list(beam_num_, sqrt(2) * width_2_);
        std::vector<bool> private_obstacle_indices(grid_num_, false);
        
        #pragma omp for
        for (int i = 0; i < cloud_size; i++)
        {
            const auto &point = cloud->points[i];
            if (!is_valid_point(point.x, point.y))
            {
                continue;
            }
            
            // 计算点到原点的距离和方向
            const double distance = sqrt(point.x * point.x + point.y * point.y);
            const double direction = atan2(point.y, point.x);
            
            // 更新射线信息
            const int beam_index = (direction + M_PI) / beam_angle_resolution;
            if (0 <= beam_index && beam_index < beam_num_)
            {
                private_beam_list[beam_index] = std::min(private_beam_list[beam_index], distance);
            }
            
            // 标记障碍物位置
            const int index = get_index_from_xy(point.x, point.y);
            if (index >= 0 && index < grid_num_)
            {
                private_obstacle_indices[index] = true;
            }
        }
        
        // 合并每个线程的结果
        #pragma omp critical
        {
            for (int i = 0; i < beam_num_; i++) {
                beam_list[i] = std::min(beam_list[i], private_beam_list[i]);
            }
            
            for (int i = 0; i < grid_num_; i++) {
                obstacle_indices[i] = obstacle_indices[i] || private_obstacle_indices[i];
            }
        }
    }
    
    // 更新障碍物栅格
    #pragma omp parallel for
    for (int i = 0; i < grid_num_; i++)
    {
        if (obstacle_indices[i])
        {
            occupancy_grid_map_[i].add_log_odds(log_odds_increase_);
        }
    }
    
    // 更新空闲栅格
    set_clear_grid_cells(beam_list, obstacle_indices, occupancy_grid_map_);
}

void DynamicPointcloudFilter::divide_cloud(const PointCloudPtr &cloud, 
                  PointCloudPtr &dynamic_cloud, 
                  PointCloudPtr &semi_dynamic_cloud,
                  PointCloudPtr &static_cloud)
{
    dynamic_cloud->points.clear();
    semi_dynamic_cloud->points.clear();
    static_cloud->points.clear();
    
    const int cloud_size = cloud->points.size();
    
    // 使用OpenMP并行
    std::vector<PointType> dynamic_points, semi_dynamic_points, static_points;
    
    #pragma omp parallel
    {
        std::vector<PointType> private_dynamic_points, private_semi_dynamic_points, private_static_points;
        
        #pragma omp for
        for (int i = 0; i < cloud_size; i++)
        {
            const auto &point = cloud->points[i];
            if (-width_2_ <= point.x && point.x <= width_2_ && 
                -width_2_ <= point.y && point.y <= width_2_)
            {
                const int index = get_index_from_xy(point.x, point.y);
                if (0 <= index && index < grid_num_)
                {
                    // 使用时间窗口平滑的平均占用率
                    const double occupancy = use_time_window_smooth_ ? 
                                            get_average_occupancy(index) : 
                                            occupancy_grid_map_[index].get_occupancy();
                    
                    if (occupancy < dynamic_threshold_)
                    {
                        // 低占用率被认为是动态障碍物
                        private_dynamic_points.push_back(point);
                    }
                    else if (occupancy < semi_dynamic_threshold_)
                    {
                        // 中等占用率被认为是半动态障碍物
                        private_semi_dynamic_points.push_back(point);
                    }
                    else
                    {
                        // 高占用率被认为是静态障碍物
                        private_static_points.push_back(point);
                    }
                }
            }
        }
        
        // 合并结果
        #pragma omp critical
        {
            dynamic_points.insert(dynamic_points.end(), private_dynamic_points.begin(), private_dynamic_points.end());
            semi_dynamic_points.insert(semi_dynamic_points.end(), private_semi_dynamic_points.begin(), private_semi_dynamic_points.end());
            static_points.insert(static_points.end(), private_static_points.begin(), private_static_points.end());
        }
    }
    
    // 拷贝点云
    dynamic_cloud->points.insert(dynamic_cloud->points.end(), dynamic_points.begin(), dynamic_points.end());
    semi_dynamic_cloud->points.insert(semi_dynamic_cloud->points.end(), semi_dynamic_points.begin(), semi_dynamic_points.end());
    static_cloud->points.insert(static_cloud->points.end(), static_points.begin(), static_points.end());
    
    // 更新点云信息
    dynamic_cloud->width = dynamic_cloud->points.size();
    dynamic_cloud->height = 1;
    semi_dynamic_cloud->width = semi_dynamic_cloud->points.size();
    semi_dynamic_cloud->height = 1;
    static_cloud->width = static_cloud->points.size();
    static_cloud->height = 1;
}

void DynamicPointcloudFilter::process_with_clustering(const PointCloudPtr &cloud,
                                                   PointCloudPtr &dynamic_cloud, 
                                                   PointCloudPtr &static_cloud)
{
    dynamic_cloud->points.clear();
    static_cloud->points.clear();
    
    if (cloud->points.empty()) {
        dynamic_cloud->width = 0;
        dynamic_cloud->height = 1;
        static_cloud->width = 0;
        static_cloud->height = 1;
        return;
    }
    
    // 创建KdTree用于聚类搜索
    pcl::search::KdTree<PointType>::Ptr tree(new pcl::search::KdTree<PointType>);
    tree->setInputCloud(cloud);
    
    // 欧氏聚类
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointType> ec;
    ec.setClusterTolerance(cluster_tolerance_);
    ec.setMinClusterSize(min_cluster_size_);
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(cluster_indices);
    
    ROS_INFO_THROTTLE(5.0, "Found %lu clusters", cluster_indices.size());
    
    // 处理每个聚类
    #pragma omp parallel for
    for (size_t i = 0; i < cluster_indices.size(); i++) {
        const auto& indices = cluster_indices[i];
        int dynamic_count = 0;
        int total_count = indices.indices.size();
        
        // 检查该聚类中动态点的比例
        for (int idx : indices.indices) {
            const auto& point = cloud->points[idx];
            int grid_idx = get_index_from_xy(point.x, point.y);
            if (grid_idx >= 0 && grid_idx < grid_num_) {
                double occupancy = use_time_window_smooth_ ? 
                                   get_average_occupancy(grid_idx) : 
                                   occupancy_grid_map_[grid_idx].get_occupancy();
                if (occupancy < dynamic_threshold_) {
                    dynamic_count++;
                }
            }
        }
        
        // 根据动态点比例决定整个聚类是否为动态
        bool is_dynamic = (double)dynamic_count / total_count > dynamic_cluster_ratio_;
        
        // 将整个聚类分配到相应的点云
        std::vector<PointType> cluster_points;
        for (int idx : indices.indices) {
            cluster_points.push_back(cloud->points[idx]);
        }
        
        // 合并结果
        #pragma omp critical
        {
            if (is_dynamic) {
                dynamic_cloud->points.insert(dynamic_cloud->points.end(), cluster_points.begin(), cluster_points.end());
            } else {
                static_cloud->points.insert(static_cloud->points.end(), cluster_points.begin(), cluster_points.end());
            }
        }
    }
    
    // 更新点云信息
    dynamic_cloud->width = dynamic_cloud->points.size();
    dynamic_cloud->height = 1;
    static_cloud->width = static_cloud->points.size();
    static_cloud->height = 1;
}

void DynamicPointcloudFilter::transform_occupancy_grid_map(const Eigen::Vector2d &translation, 
                                  double diff_yaw, 
                                  OccupancyGridMap &map)
{
    const double dx = translation.x();
    const double dy = translation.y();
    const double c_yaw = cos(diff_yaw);
    const double s_yaw = sin(diff_yaw);
    
    // 计算栅格偏移量
    const double dx_grid = dx / resolution_;
    const double dy_grid = dy / resolution_;
    
    // 创建仿射变换矩阵
    Eigen::Matrix3d affine;
    affine << c_yaw, -s_yaw, dx_grid,
             s_yaw, c_yaw, dy_grid,
             0, 0, 1;
    
    const Eigen::Matrix3d affine_inverse = affine.inverse();
    
    // 创建临时栅格地图
    OccupancyGridMap new_map(grid_num_);
    
    // 使用OpenMP并行处理栅格
    #pragma omp parallel for
    for (int i = 0; i < grid_num_; i++)
    {
        const double x_i = get_x_index_from_index(i) - grid_width_2_;
        const double y_i = get_y_index_from_index(i) - grid_width_2_;
        
        Eigen::Vector3d ogm_i(x_i, y_i, 1);
        Eigen::Vector3d map_i = affine_inverse * ogm_i;
        
        // 双线性插值
        const int x_0 = std::floor(map_i(0));
        const int x_1 = x_0 + 1;
        const int y_0 = std::floor(map_i(1));
        const int y_1 = y_0 + 1;
        
        if (x_0 < -grid_width_2_ || grid_width_2_ <= x_1 ||
            y_0 < -grid_width_2_ || grid_width_2_ <= y_1)
        {
            continue;
        }
        
        const int index_0_0 = (y_0 + grid_width_2_) * grid_width_ + x_0 + grid_width_2_;
        const int index_0_1 = (y_1 + grid_width_2_) * grid_width_ + x_0 + grid_width_2_;
        const int index_1_0 = (y_0 + grid_width_2_) * grid_width_ + x_1 + grid_width_2_;
        const int index_1_1 = (y_1 + grid_width_2_) * grid_width_ + x_1 + grid_width_2_;
        
        if (index_0_0 < 0 || index_0_0 >= grid_num_ ||
            index_0_1 < 0 || index_0_1 >= grid_num_ ||
            index_1_0 < 0 || index_1_0 >= grid_num_ ||
            index_1_1 < 0 || index_1_1 >= grid_num_)
        {
            continue;
        }
        
        const Eigen::Vector2d y_vec(y_1 - map_i(1), map_i(1) - y_0);
        const Eigen::Vector2d x_vec(x_1 - map_i(0), map_i(0) - x_0);
        
        Eigen::Matrix2d value_mat;
        value_mat << map[index_0_0].get_occupancy(), map[index_1_0].get_occupancy(),
                    map[index_0_1].get_occupancy(), map[index_1_1].get_occupancy();
        
        double ogm_value = y_vec.transpose() * value_mat * x_vec;
        
        // 防止极端值
        ogm_value = std::max(0.001, std::min(0.999, ogm_value));
        new_map[i].log_odds = std::log(ogm_value / (1.0 - ogm_value));
    }
    
    map = new_map;
}

void DynamicPointcloudFilter::set_clear_grid_cells(const std::vector<double> &beam_list,
                          const std::vector<bool> &obstacle_indices,
                          OccupancyGridMap &map)
{
    std::vector<bool> clear_indices(grid_num_, false);
    const double beam_angle_resolution = 2.0 * M_PI / beam_num_;
    
    // 使用OpenMP并行处理光线
    #pragma omp parallel
    {
        std::vector<bool> private_clear_indices(grid_num_, false);
        
        #pragma omp for
        for (int i = 0; i < beam_num_; i++)
        {
            double direction = i * beam_angle_resolution - M_PI;
            direction = atan2(sin(direction), cos(direction));
            
            const double c = cos(direction);
            const double s = sin(direction);
            
            // 光线投射直到遇到障碍物
            for (double range = 0.0; range < beam_list[i]; range += resolution_)
            {
                const double x = range * c;
                const double y = range * s;
                
                if (is_valid_point(x, y))
                {
                    const int index = get_index_from_xy(x, y);
                    if (index >= 0 && index < grid_num_ && !obstacle_indices[index])
                    {
                        private_clear_indices[index] = true;
                    }
                    else
                    {
                        break;
                    }
                }
                else
                {
                    break;
                }
            }
        }
        
        // 合并结果
        #pragma omp critical
        {
            for (int i = 0; i < grid_num_; i++) {
                clear_indices[i] = clear_indices[i] || private_clear_indices[i];
            }
        }
    }
    
    // 降低空闲栅格的占用率
    #pragma omp parallel for
    for (int i = 0; i < grid_num_; i++)
    {
        if (clear_indices[i])
        {
            map[i].add_log_odds(-log_odds_decrease_);
        }
    }
}

double DynamicPointcloudFilter::get_average_occupancy(int index)
{
    if (history_maps_.empty()) {
        return occupancy_grid_map_[index].get_occupancy();
    }
    
    double sum = occupancy_grid_map_[index].get_occupancy();
    int count = 1;
    
    for (const auto &map : history_maps_) {
        sum += map[index].get_occupancy();
        count++;
    }
    
    return sum / count;
}

int DynamicPointcloudFilter::get_index_from_xy(const double x, const double y)
{
    const int _x = floor(x / resolution_ + 0.5) + grid_width_2_;
    const int _y = floor(y / resolution_ + 0.5) + grid_width_2_;
    return _y * grid_width_ + _x;
}

int DynamicPointcloudFilter::get_x_index_from_index(const int index)
{
    return index % grid_width_;
}

int DynamicPointcloudFilter::get_y_index_from_index(const int index)
{
    return index / grid_width_;
}

bool DynamicPointcloudFilter::is_valid_point(double x, double y)
{
    if (x < -width_2_ || x > width_2_ || y < -width_2_ || y > width_2_)
    {
        return false;
    }
    
    const int index = get_index_from_xy(x, y);
    if (index < 0 || index >= grid_num_)
    {
        return false;
    }
    
    return true;
}

} // namespace kuavo_nav_demo

int main(int argc, char** argv)
{
    ros::init(argc, argv, "dynamic_pointcloud_filter");
    kuavo_nav_demo::DynamicPointcloudFilter filter;
    ros::spin();
    return 0;
} 