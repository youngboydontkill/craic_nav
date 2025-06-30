#include "kuavo_nav_demo/ground_proximity_filter.h"

namespace kuavo_nav_demo {

GroundProximityFilter::GroundProximityFilter() : 
    nh_("~"), 
    listener_(tf_buffer_),
    cloud_sub_(nh_, "cloud", 10),
    odom_sub_(nh_, "odom", 10),
    sync_(sync_subs(10), cloud_sub_, odom_sub_),
    initialized_(false)
{
    // 地面过滤参数
    nh_.param("distance_threshold", distance_threshold_, 0.1);
    nh_.param("normal_distance_weight", normal_distance_weight_, 0.1);
    nh_.param("max_iterations", max_iterations_, 100);
    nh_.param("optimize_coefficients", optimize_coefficients_, true);
    nh_.param("search_radius", search_radius_, 0.5);
    nh_.param("min_neighbors", min_neighbors_, 5);
    nh_.param("consistency_threshold", consistency_threshold_, 0.6);
    nh_.param("use_voxel_filter", use_voxel_filter_, false);
    nh_.param("voxel_size", voxel_size_, 0.05);

    // 动态过滤参数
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

    // 设置发布者
    filtered_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("filtered_cloud", 1);
    ground_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("ground_cloud", 1);
    removed_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("removed_cloud", 1);
    static_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("static_cloud", 1);
    dynamic_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("dynamic_cloud", 1);
    semi_dynamic_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("semi_dynamic_cloud", 1);

    // 注册同步回调函数
    sync_.registerCallback(boost::bind(&GroundProximityFilter::callback, this, _1, _2));

    // 初始化栅格地图
    occupancy_grid_map_.resize(grid_num_);

    ROS_INFO("=== Enhanced Ground Proximity Filter with Dynamic Filtering ===");
    ROS_INFO("Ground filter - Distance threshold: %f", distance_threshold_);
    ROS_INFO("Ground filter - Search radius: %f", search_radius_);
    ROS_INFO("Ground filter - Consistency threshold: %f", consistency_threshold_);
    ROS_INFO("Dynamic filter - Resolution: %f", resolution_);
    ROS_INFO("Dynamic filter - Width: %f", width_);
    ROS_INFO("Dynamic filter - Dynamic threshold: %f", dynamic_threshold_);
    ROS_INFO("Dynamic filter - Semi-dynamic threshold: %f", semi_dynamic_threshold_);
    ROS_INFO("Use clustering: %s", use_clustering_ ? "true" : "false");
    ROS_INFO("Use time window smooth: %s", use_time_window_smooth_ ? "true" : "false");
}

void GroundProximityFilter::callback(const sensor_msgs::PointCloud2ConstPtr &msg_cloud, 
                    const nav_msgs::OdometryConstPtr &msg_odom)
{
    ROS_INFO_ONCE("Processing synchronized pointcloud and odometry...");
    
    // 转换点云格式
    PointCloudPtr cloud(new PointCloud);
    
    try {
        // 处理可能缺少字段的点云
        pcl::PCLPointCloud2 pcl_pc2;
        pcl_conversions::toPCL(*msg_cloud, pcl_pc2);
        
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
        cloud->points.resize(temp_cloud->points.size());
        cloud->width = temp_cloud->width;
        cloud->height = temp_cloud->height;
        
        for (size_t i = 0; i < temp_cloud->points.size(); i++) {
            cloud->points[i].x = temp_cloud->points[i].x;
            cloud->points[i].y = temp_cloud->points[i].y;
            cloud->points[i].z = temp_cloud->points[i].z;
            
            // 设置默认值
            cloud->points[i].intensity = 0.0;
            cloud->points[i].normal_x = 0.0;
            cloud->points[i].normal_y = 0.0;
            cloud->points[i].normal_z = 0.0;
            cloud->points[i].curvature = 0.0; // curvature用于存储time
        }
        
        // 如果有intensity字段，尝试复制
        if (has_intensity) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr intensity_cloud(new pcl::PointCloud<pcl::PointXYZI>);
            pcl::fromPCLPointCloud2(pcl_pc2, *intensity_cloud);
            
            for (size_t i = 0; i < cloud->points.size(); i++) {
                cloud->points[i].intensity = intensity_cloud->points[i].intensity;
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
                for (size_t i = 0; i < cloud->points.size(); i++) {
                    size_t offset = pcl_pc2.fields[time_field_idx].offset + i * pcl_pc2.point_step;
                    float time_value;
                    memcpy(&time_value, &pcl_pc2.data[offset], sizeof(float));
                    cloud->points[i].curvature = time_value; // 使用curvature存储time
                }
            }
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
                for (size_t i = 0; i < cloud->points.size(); i++) {
                    size_t offset = pcl_pc2.fields[ring_field_idx].offset + i * pcl_pc2.point_step;
                    uint16_t ring_value;
                    memcpy(&ring_value, &pcl_pc2.data[offset], sizeof(uint16_t));
                    cloud->points[i].normal_z = ring_value; // 临时存储ring信息
                }
            }
        }
    }
    catch (const std::exception& e) {
        ROS_ERROR("Error converting point cloud: %s", e.what());
        return;
    }
    
    // 如果使用体素滤波进行下采样
    if (use_voxel_filter_ && voxel_size_ > 0)
    {
        PointCloudPtr cloud_filtered(new PointCloud);
        pcl::VoxelGrid<PointType> voxel_filter;
        voxel_filter.setInputCloud(cloud);
        voxel_filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
        voxel_filter.filter(*cloud_filtered);
        cloud = cloud_filtered;
    }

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
    
    // 地面分割
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices);
    segmentGround(cloud, coefficients, ground_indices);

    // 应用标签一致性滤波
    PointCloudPtr ground_filtered_cloud(new PointCloud);
    labelConsistencyFilter(cloud, ground_indices, ground_filtered_cloud);
    
    // 提取地面点云
    PointCloudPtr ground_cloud(new PointCloud);
    pcl::ExtractIndices<PointType> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(ground_indices);
    extract.setNegative(false);
    extract.filter(*ground_cloud);
    
    // 提取移除的点云
    PointCloudPtr removed_cloud(new PointCloud);
    pcl::PointIndices::Ptr removed_indices(new pcl::PointIndices);
    
    // 创建一个标志数组来标记哪些点被保留
    std::vector<bool> is_kept(cloud->size(), false);
    
    // 标记所有在ground_filtered_cloud中的点
    for (size_t i = 0; i < ground_filtered_cloud->points.size(); i++) {
        for (size_t j = 0; j < cloud->size(); j++) {
            if (!is_kept[j] && 
                fabs(cloud->points[j].x - ground_filtered_cloud->points[i].x) < 1e-5 &&
                fabs(cloud->points[j].y - ground_filtered_cloud->points[i].y) < 1e-5 &&
                fabs(cloud->points[j].z - ground_filtered_cloud->points[i].z) < 1e-5) {
                is_kept[j] = true;
                break;
            }
        }
    }
    
    // 收集所有未被保留的点索引
    for (size_t i = 0; i < cloud->size(); i++) {
        if (!is_kept[i]) {
            removed_indices->indices.push_back(i);
        }
    }
    
    // 提取被移除的点云
    extract.setIndices(removed_indices);
    extract.filter(*removed_cloud);

    // 对地面过滤后的点云进行动态过滤
    PointCloudPtr dynamic_cloud(new PointCloud);
    PointCloudPtr semi_dynamic_cloud(new PointCloud);
    PointCloudPtr static_cloud(new PointCloud);
    
    if (use_clustering_) {
        // 使用聚类方法过滤
        process_with_clustering(ground_filtered_cloud, dynamic_cloud, static_cloud);
    } else {
        // 使用普通多级方法过滤
        divide_cloud(ground_filtered_cloud, dynamic_cloud, semi_dynamic_cloud, static_cloud);
    }

    // 发布所有结果
    sensor_msgs::PointCloud2 filtered_msg, ground_msg, removed_msg, static_msg, dynamic_msg, semi_dynamic_msg;
    pcl::toROSMsg(*ground_filtered_cloud, filtered_msg);
    pcl::toROSMsg(*ground_cloud, ground_msg);
    pcl::toROSMsg(*removed_cloud, removed_msg);
    pcl::toROSMsg(*static_cloud, static_msg);
    pcl::toROSMsg(*dynamic_cloud, dynamic_msg);
    pcl::toROSMsg(*semi_dynamic_cloud, semi_dynamic_msg);
    
    filtered_msg.header = msg_cloud->header;
    ground_msg.header = msg_cloud->header;
    removed_msg.header = msg_cloud->header;
    static_msg.header = msg_cloud->header;
    dynamic_msg.header = msg_cloud->header;
    semi_dynamic_msg.header = msg_cloud->header;
    
    filtered_cloud_pub_.publish(filtered_msg);
    ground_cloud_pub_.publish(ground_msg);
    removed_cloud_pub_.publish(removed_msg);
    static_cloud_pub_.publish(static_msg);
    dynamic_cloud_pub_.publish(dynamic_msg);
    semi_dynamic_cloud_pub_.publish(semi_dynamic_msg);
    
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
    
    ROS_INFO("Points: original=%lu, ground_filtered=%lu, ground=%lu, removed=%lu, static=%lu, dynamic=%lu, semi_dynamic=%lu", 
            cloud->size(), ground_filtered_cloud->size(), ground_cloud->size(), removed_cloud->size(), 
            static_cloud->size(), dynamic_cloud->size(), semi_dynamic_cloud->size());
}

void GroundProximityFilter::segmentGround(const PointCloudPtr &cloud, 
                                         pcl::ModelCoefficients::Ptr &coefficients,
                                         pcl::PointIndices::Ptr &inliers)
{
    // 创建分割对象
    pcl::SACSegmentation<PointType> seg;
    seg.setOptimizeCoefficients(optimize_coefficients_);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(max_iterations_);
    seg.setDistanceThreshold(distance_threshold_);
    seg.setInputCloud(cloud);
    
    // 设置与Z轴平行的约束
    Eigen::Vector3f axis(0.0, 0.0, 1.0);
    seg.setAxis(axis);
    seg.setEpsAngle(30.0f * (M_PI / 180.0f)); // 允许30度的偏离
    
    // 执行分割
    seg.segment(*inliers, *coefficients);
    
    if (inliers->indices.empty())
    {
        ROS_WARN("Could not estimate a planar model for the given dataset.");
    }
    else
    {
        ROS_INFO("Ground plane segmentation: found %lu inliers", inliers->indices.size());
    }
}

void GroundProximityFilter::labelConsistencyFilter(const PointCloudPtr &cloud,
                                                  const pcl::PointIndices::Ptr &ground_indices,
                                                  PointCloudPtr &filtered_cloud)
{
    filtered_cloud->clear();
    
    if (cloud->empty()) {
        return;
    }
    
    // 创建标签数组：0表示未分类，1表示地面，2表示非地面
    std::vector<int> point_labels(cloud->size(), 0);
    
    // 标记地面点
    for (const auto &idx : ground_indices->indices) {
        point_labels[idx] = 1; // 地面
    }
    
    // 标记非地面点
    for (size_t i = 0; i < cloud->size(); i++) {
        if (point_labels[i] == 0) {
            point_labels[i] = 2; // 非地面
        }
    }
    
    // 创建KD树用于邻域搜索
    KdTree kdtree;
    kdtree.setInputCloud(cloud);
    
    // 存储每个点是否应该保留
    std::vector<bool> keep_point(cloud->size(), true);
    
    // OpenMP并行处理
    #pragma omp parallel for
    for (size_t i = 0; i < cloud->size(); i++) {
        // 只检查非地面点
        if (point_labels[i] == 2) {
            // 如果一个点的邻域内多数是地面点，那么这个点很可能是地面附近的动态障碍物
            if (!checkNeighborConsistency(cloud, point_labels, kdtree, i, 2)) {
                // 在邻域内地面点占多数，认为这是靠近地面的动态点
                #pragma omp critical
                {
                    keep_point[i] = false;
                }
            }
        }
    }
    
    // 构建过滤后的点云
    filtered_cloud->points.reserve(cloud->size());
    for (size_t i = 0; i < cloud->size(); i++) {
        if (keep_point[i]) {
            filtered_cloud->points.push_back(cloud->points[i]);
        }
    }
    
    filtered_cloud->width = filtered_cloud->points.size();
    filtered_cloud->height = 1;
    filtered_cloud->is_dense = false;
}

bool GroundProximityFilter::checkNeighborConsistency(const PointCloudPtr &cloud,
                                                    const std::vector<int> &point_labels,
                                                    const KdTree &kdtree,
                                                    int point_idx,
                                                    int label)
{
    std::vector<int> k_indices;
    std::vector<float> k_sqr_distances;
    
    // 搜索指定半径内的点
    kdtree.radiusSearch(point_idx, search_radius_, k_indices, k_sqr_distances);
    
    if (k_indices.size() < min_neighbors_) {
        return true; // 邻居太少，默认保留
    }
    
    // 统计邻居中同标签的点的数量
    int label_count = 0;
    int ground_count = 0;
    
    for (const auto &idx : k_indices) {
        if (point_labels[idx] == label) {
            label_count++;
        } else if (point_labels[idx] == 1) { // 地面点
            ground_count++;
        }
    }
    
    // 如果地面点比例超过阈值，且非地面邻居较少，认为是靠近地面的动态点
    double ground_ratio = static_cast<double>(ground_count) / k_indices.size();
    return ground_ratio < consistency_threshold_;
}

void GroundProximityFilter::input_cloud_to_occupancy_grid_map(const PointCloudPtr &cloud)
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

void GroundProximityFilter::divide_cloud(const PointCloudPtr &cloud, 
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

void GroundProximityFilter::process_with_clustering(const PointCloudPtr &cloud,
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

void GroundProximityFilter::transform_occupancy_grid_map(const Eigen::Vector2d &translation, 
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

void GroundProximityFilter::set_clear_grid_cells(const std::vector<double> &beam_list,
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

double GroundProximityFilter::get_average_occupancy(int index)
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

int GroundProximityFilter::get_index_from_xy(const double x, const double y)
{
    const int _x = floor(x / resolution_ + 0.5) + grid_width_2_;
    const int _y = floor(y / resolution_ + 0.5) + grid_width_2_;
    return _y * grid_width_ + _x;
}

int GroundProximityFilter::get_x_index_from_index(const int index)
{
    return index % grid_width_;
}

int GroundProximityFilter::get_y_index_from_index(const int index)
{
    return index / grid_width_;
}

bool GroundProximityFilter::is_valid_point(double x, double y)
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
    ros::init(argc, argv, "enhanced_ground_proximity_filter");
    kuavo_nav_demo::GroundProximityFilter filter;
    ros::spin();
    return 0;
} 