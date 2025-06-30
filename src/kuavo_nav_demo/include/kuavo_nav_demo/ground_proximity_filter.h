#ifndef KUAVO_NAV_DEMO_GROUND_PROXIMITY_FILTER_H
#define KUAVO_NAV_DEMO_GROUND_PROXIMITY_FILTER_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2/utils.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <omp.h>

namespace kuavo_nav_demo {

class GroundProximityFilter
{
public:
    typedef pcl::PointXYZINormal PointType;
    typedef pcl::PointCloud<PointType> PointCloud;
    typedef pcl::PointCloud<PointType>::Ptr PointCloudPtr;
    typedef pcl::search::KdTree<PointType> KdTree;

    // 栅格单元类
    class GridCell
    {
    public:
        GridCell(void)
        {
            log_odds = 0;
        }
        
        double get_occupancy(void) const
        {
            return 1.0 / (1 + exp(-log_odds));
        }
        
        double get_log_odds(void) const
        {
            return log_odds;
        }
        
        void add_log_odds(double lo)
        {
            log_odds += lo;
        }

        double log_odds;
    };
    
    typedef std::vector<GridCell> OccupancyGridMap;

    GroundProximityFilter();
    ~GroundProximityFilter() = default;

private:
    // 同步回调函数
    void callback(const sensor_msgs::PointCloud2ConstPtr &msg_cloud, 
                 const nav_msgs::OdometryConstPtr &msg_odom);
    
    // 地面分割
    void segmentGround(const PointCloudPtr &cloud, 
                       pcl::ModelCoefficients::Ptr &coefficients,
                       pcl::PointIndices::Ptr &inliers);
    
    // 标签一致性检查
    void labelConsistencyFilter(const PointCloudPtr &cloud,
                               const pcl::PointIndices::Ptr &ground_indices,
                               PointCloudPtr &filtered_cloud);
    
    // 对非地面点进行近邻一致性检查
    bool checkNeighborConsistency(const PointCloudPtr &cloud,
                                  const std::vector<int> &point_labels,
                                  const KdTree &kdtree,
                                  int point_idx,
                                  int label);

    // 动态过滤相关函数
    void input_cloud_to_occupancy_grid_map(const PointCloudPtr &cloud);
    
    void divide_cloud(const PointCloudPtr &cloud, 
                     PointCloudPtr &dynamic_cloud,
                     PointCloudPtr &semi_dynamic_cloud, 
                     PointCloudPtr &static_cloud);

    // 使用聚类的高级过滤方法
    void process_with_clustering(const PointCloudPtr &cloud,
                              PointCloudPtr &dynamic_cloud,
                              PointCloudPtr &static_cloud);

    void transform_occupancy_grid_map(const Eigen::Vector2d &translation, 
                                     double diff_yaw, 
                                     OccupancyGridMap &map);

    void set_clear_grid_cells(const std::vector<double> &beam_list,
                             const std::vector<bool> &obstacle_indices,
                             OccupancyGridMap &map);

    int get_index_from_xy(const double x, const double y);
    
    int get_x_index_from_index(const int index);
    
    int get_y_index_from_index(const int index);
    
    bool is_valid_point(double x, double y);
    
    // 获取时间窗口平滑的平均占用率
    double get_average_occupancy(int index);

private:
    ros::NodeHandle nh_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    
    // 同步订阅者
    typedef message_filters::sync_policies::ApproximateTime<
        sensor_msgs::PointCloud2, nav_msgs::Odometry> sync_subs;
    message_filters::Subscriber<sensor_msgs::PointCloud2> cloud_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> odom_sub_;
    message_filters::Synchronizer<sync_subs> sync_;
    
    // 发布者
    ros::Publisher filtered_cloud_pub_;
    ros::Publisher ground_cloud_pub_;
    ros::Publisher removed_cloud_pub_;
    ros::Publisher static_cloud_pub_;
    ros::Publisher dynamic_cloud_pub_;
    ros::Publisher semi_dynamic_cloud_pub_;
    
    // 地面过滤参数
    double distance_threshold_;        // 地面分割的距离阈值
    double normal_distance_weight_;    // 法线权重参数（用于RANSAC）
    int max_iterations_;               // RANSAC最大迭代次数
    bool optimize_coefficients_;       // 是否优化平面系数
    double search_radius_;             // 邻近搜索半径
    int min_neighbors_;                // 最小邻居数
    double consistency_threshold_;     // 一致性阈值（邻居中地面点的比例）
    bool use_voxel_filter_;            // 是否使用体素滤波进行下采样
    double voxel_size_;                // 体素大小
    
    // 动态过滤参数
    double resolution_;                // 栅格分辨率
    double width_;                     // 栅格地图宽度
    double width_2_;                   // 栅格地图宽度的一半
    int grid_width_;                   // 栅格宽度
    int grid_width_2_;                 // 栅格宽度的一半
    int grid_num_;                     // 栅格总数
    double occupancy_threshold_;       // 占用率阈值
    int beam_num_;                     // 激光束数量
    double log_odds_increase_;         // 对数概率增加值
    double log_odds_decrease_;         // 对数概率减少值
    
    // 多级动态过滤参数
    double dynamic_threshold_;         // 动态障碍物阈值
    double semi_dynamic_threshold_;    // 半动态障碍物阈值
    
    // 聚类参数
    double cluster_tolerance_;         // 聚类距离容差
    int min_cluster_size_;             // 最小聚类点数
    int max_cluster_size_;             // 最大聚类点数
    double dynamic_cluster_ratio_;     // 聚类中动态点比例阈值
    bool use_clustering_;              // 是否使用聚类方法
    
    // 时间窗口平滑参数
    static const int MAX_HISTORY = 5;
    int history_size_;                 // 历史地图数量
    std::vector<OccupancyGridMap> history_maps_;
    bool use_time_window_smooth_;      // 是否使用时间窗口平滑
    
    // 位置记录
    bool initialized_;                 // 是否已初始化
    Eigen::Vector2d last_position_;    // 上一帧位置
    double last_yaw_;                  // 上一帧偏航角
    
    // 栅格地图
    OccupancyGridMap occupancy_grid_map_;
};

} // namespace kuavo_nav_demo

#endif // KUAVO_NAV_DEMO_GROUND_PROXIMITY_FILTER_H 