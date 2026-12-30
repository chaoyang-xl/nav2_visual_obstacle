// Copyright 2026 MoveBot Visual Obstacle Avoidance
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.


// ============================================================================
// MoveBot 视觉避障核心节点（depth_obstacle_node）
// 功能：订阅深度相机图像与内参，通过 TF 投影到地面坐标系（base_footprint），
//      进行高度/距离/横向过滤、2D 柱体素去噪与空地投票，
//      输出虚拟 2D 激光（/visual_obstacle/scan）、3D 点云（/visual_obstacle/points）
//      以及 RViz 检测区域可视化标记（/visual_obstacle/markers）。
// ============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace nav2_visual_obstacle
{
// 仅对通过密度过滤的柱输出距离，保留柱内实际覆盖的全部射线。
struct Column
{
  int count{0};
  int first{std::numeric_limits<int>::max()};
  int last{-1};
  double nearest{std::numeric_limits<double>::infinity()};
  double bearing_sum{0.0};
  bool lidar_matched{false};
};

struct Ray
{
  double dx, dy, dz;  // 单位光轴深度对应的地面参考系位移
  double lateral, horizontal, bearing;
  int beam;
  bool allow_inf;
};

// 2D 地面网格柱键（按水平坐标 ix, iy 归类，用于整柱密度去噪）
struct ColKey
{
  int32_t ix;
  int32_t iy;

  bool operator==(const ColKey & other) const noexcept
  {
    return ix == other.ix && iy == other.iy;
  }
};

// 2D 地面网格柱键（按水平坐标 ix, iy 归类，用于整柱密度去噪）
struct ColKeyHash
{
  size_t operator()(const ColKey & k) const noexcept
  {
    uint64_t h = static_cast<uint64_t>(static_cast<uint32_t>(k.ix)) * 73856093ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.iy)) * 19349663ULL;
    return static_cast<size_t>(h);
  }
};

// 3D 体素网格键（按 ix, iy, iz 合并同体素内的障碍点）
struct VoxelKey
{
  int32_t ix;
  int32_t iy;
  int32_t iz;

  bool operator==(const VoxelKey & other) const noexcept
  {
    return ix == other.ix && iy == other.iy && iz == other.iz;
  }
};

// 3D 体素网格键（按 ix, iy, iz 合并同体素内的障碍点）
struct VoxelKeyHash
{
  size_t operator()(const VoxelKey & k) const noexcept
  {
    uint64_t h = static_cast<uint64_t>(static_cast<uint32_t>(k.ix)) * 73856093ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.iy)) * 19349663ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.iz)) * 83492791ULL;
    return static_cast<size_t>(h);
  }
};

// 单个 3D 体素内的点坐标累加器（用于计算体素质心）
struct VoxelAccum
{
  double sum_x{0.0};
  double sum_y{0.0};
  double sum_z{0.0};
  int count{0};
};

// 节点运行参数集合（支持启动加载与 ros2 param set 在线热更新）
struct Params
{
  // 坐标系与话题相关参数
  std::string target_frame{"base_footprint"};           // 地面参考坐标系（地面 z = 0）
  std::string scan_frame{"visual_scan_frame"};          // 虚拟 2D 激光坐标系（相机水平投影）
  std::string camera_optical_frame_override{""};        // 可选：手动覆盖深度图光学帧名
  bool publish_scan_frame_tf{true};                     // 是否自动发布 target_frame -> scan_frame 静态 TF

  // 可选：解耦式相机外参静态 TF（例如 laser_link -> camera_link）
  // 实车部署开启后，无需修改原工程的 robot_tf.yaml 即可接通相机 TF 树
  bool publish_camera_extrinsic_tf{false};
  std::string camera_parent_frame{"laser_link"};
  std::string camera_child_frame{"camera_link"};
  std::vector<double> camera_xyz{0.042936580, 0.055750330, -0.087401301};
  std::vector<double> camera_rpy{-0.002016586, 0.026141056, -0.005177480};

  // 高度过滤参数（相对 target_frame 地面 z = 0.0 m；启用地面平面拟合后相对拟合地面 h = 0.0 m）
  double min_obstacle_height{0.06};                     // 最小障碍高度（低于视为地面/地垫忽略）
  double max_obstacle_height{1.20};                     // 最大障碍高度（高于视为高空横梁/天花板忽略）
  double ground_slope_tolerance{0.005};                 // 随距离递增的地面坡度/俯仰角误差补偿系数（m/m）
  double min_ground_height{-0.20};                      // 有限深度点的最低有效高度（含远景）

  // 受约束地面平面拟合参数（仅替换地面零点 z=0，带 TF 先验约束与内点不足自动回退）
  bool enable_ground_plane_fit{true};                   // 是否启用受约束地面平面拟合（false 退回固定 TF z=0）
  double ground_fit_band_m{0.15};                       // 候选地面点的 TF 高度先验带 |z| <= band（m）
  double ground_fit_max_tilt_deg{5.0};                  // 允许拟合地面相对水平面的最大倾角（度），防止误拟合墙面/斜坡
  double ground_fit_max_offset_m{0.08};                 // 允许拟合地面在车体原点处的最大高度偏移 |z0|（m），防止误拟合桌面/箱顶
  double ground_fit_inlier_threshold{0.025};            // RANSAC 内点判定距离阈值（m）
  int ground_fit_min_inliers{150};                      // 接受新平面所需的最少降采样内点数（不足时沿用平滑平面/回退 z=0）
  double ground_fit_smoothing_alpha{0.25};              // 帧间 EMA 平滑系数 (0, 1]，越大响应越快、越小越稳

  // 距离与视场角过滤参数（水平距离相对相机地面投影点）
  double min_obstacle_distance{0.25};                   // 最小检测水平距离（m）
  double max_obstacle_distance{6.00};                   // 最大检测水平距离（m）
  double min_depth_raw{0.20};                           // 相机原始光轴深度下限（m）
  double max_depth_raw{7.00};                           // 相机原始光轴深度上限（m）
  double max_lateral_distance{4.00};                    // 横向检测半宽上限 |y|（m）
  bool use_custom_fov{false};                           // 是否手动指定水平视场角（false 则按内参自动计算）
  double fov_min_angle_deg{-43.0};                      // 自定义视场右边界角（度）
  double fov_max_angle_deg{43.0};                       // 自定义视场左边界角（度）

  // 降采样、图像 ROI 裁剪与去噪参数
  int frame_stride{1};                                  // 帧采样步长（1=每帧都处理，2=每2帧处理1帧，按硬件负载调节）
  int pixel_stride{2};                                  // 像素采样步长（2 表示每 2×2 采 1 点）
  double roi_top_ratio{0.0};                            // 图像有效区域上边界比例 [0, 1]
  double roi_bottom_ratio{1.0};                         // 图像有效区域下边界比例 [0, 1]
  double roi_left_ratio{0.0};                           // 图像有效区域左边界比例 [0, 1]
  double roi_right_ratio{1.0};                          // 图像有效区域右边界比例 [0, 1]
  double voxel_size{0.05};                              // 体素网格边长（m，建议与代价地图分辨率一致）
  int min_points_per_cell{4};                           // 单个 (ix, iy) 垂直柱内最少像素数（过滤孤立飞点）
  int min_neighbors_per_cell{1};                        // 3×3 邻域内至少需要的相邻有效障碍柱数（0=关闭，1=滤除单格浮空孤岛）
  double max_depth_jump_m{0.15};                        // 深度跳变飞点阈值（m，<=0关闭；与4邻域跳变超过该值且支持不足则丢弃）
  int min_ground_points_per_beam{3};                    // 每条射线所需最少远景和有效 +inf 票数

  // 虚拟 2D LaserScan 输出参数
  double scan_angle_increment_deg{0.75};                // 虚拟激光角分辨率（度）
  double scan_range_min{0.20};                          // LaserScan 消息声明的最小测距（m）
  double scan_range_max{10.0};                          // LaserScan 消息声明的最大测距（m，需大于清除半径）
  bool clear_free_space{true};                          // 是否对已确认空地射线发 +inf 触发 Nav2 动态清除

  // 激光辅助去重参数（方案 A：剔除已被单线激光扫到的重合障碍，视觉仅作增量补充）
  bool enable_lidar_filter{true};                       // 是否启用激光辅助去重（激光断流或超时时自动回退全量视觉）
  std::string lidar_scan_topic{"/scan"};                // 单线激光雷达话题
  bool lidar_use_best_effort_qos{false};                // 激光订阅 QoS：false=RELIABLE（匹配实车 LSLiDAR 与仿真，防高负载丢包）；true=BEST_EFFORT
  double lidar_match_radius{0.20};                      // 2D 欧氏匹配基础半径（m）
  double lidar_match_range_scale{0.04};                 // 随距离放宽的匹配容差系数（tol = radius + scale * dist）
  bool lidar_suppress_behind{true};                     // 同射线方向上，若视觉障碍位于激光命中之后（r_v >= r_l）也一并剔除
  double lidar_max_age_sec{1.5};                        // 激光数据最大有效时效（秒），超时自动回退全量视觉

  // 3D VoxelLayer 双稀疏观测源参数（feat/VoxelLayer 默认 voxel_mode=true）
  bool voxel_mode{true};                                // true=双稀疏 3D 点云接入 VoxelLayer（不发 2D scan）；false=兼容 2D LaserScan 接入 ObstacleLayer
  int clear_pixel_stride{10};                           // 稀疏 3D 清障点云像素步长（10 表示 640×480 每 10×10 采 1 点，实测约 2,150~2,500 点/帧，较原始降采样点云轻 ~25~30 倍）
  double clear_endpoint_backoff_m{0.05};                // 有限深度清障端点向相机回退距离（m，约 1 体素，防清障射线误削静止障碍物前表面）

  // 深度单位缩放、调试话题与 TF 超时参数
  double depth_unit_scale{0.001};                       // 16UC1 深度缩放因子（毫米转米为 0.001）
  bool publish_pointcloud{true};                        // 是否发布 /visual_obstacle/points 3D 障碍体素点云
  bool publish_markers{true};                           // 是否发布 RViz 检测区域可视化 Marker
  double tf_lookup_timeout_sec{0.05};                   // 查询相机到地面坐标系 TF 的超时时间（秒）
};

class DepthObstacleNode : public rclcpp::Node
{
public:
  DepthObstacleNode()
  : Node("depth_obstacle_node")
  {
    declareAndLoadParameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    maybePublishCameraExtrinsicTf();

    const std::string depth_topic = this->get_parameter("depth_image_topic").as_string();
    const std::string info_topic = this->get_parameter("camera_info_topic").as_string();
    const std::string scan_topic = this->get_parameter("output_scan_topic").as_string();
    const std::string cloud_topic = this->get_parameter("output_points_topic").as_string();
    const std::string clear_cloud_topic = this->get_parameter("output_clear_points_topic").as_string();
    const std::string markers_topic = this->get_parameter("output_markers_topic").as_string();
    const bool use_best_effort = this->get_parameter("use_best_effort_qos").as_bool();
    voxel_mode_ = params_.voxel_mode;

    // 默认使用 RELIABLE QoS，避免 640×480（约 1.2 MB）大图在 UDP 分片传输时丢包，
    // 同时匹配奥比中光 Gemini 336L 驱动（默认 RELIABLE）与 Gazebo ros_gz_bridge（RELIABLE）
    auto sub_qos = use_best_effort ?
      rclcpp::SensorDataQoS() :
      rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic, sub_qos,
      std::bind(&DepthObstacleNode::cameraInfoCallback, this, std::placeholders::_1));

    depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      depth_topic, sub_qos,
      std::bind(&DepthObstacleNode::depthCallback, this, std::placeholders::_1));

    // 激光订阅默认使用 RELIABLE（匹配实车 LSLiDAR 与仿真，避免高负载下 BEST_EFFORT 丢包断流）；
    // 若接入仅发布 BEST_EFFORT 的第三方雷达驱动，可将 lidar_use_best_effort_qos 设为 true
    auto lidar_qos = params_.lidar_use_best_effort_qos ?
      rclcpp::SensorDataQoS() :
      rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      params_.lidar_scan_topic, lidar_qos,
      std::bind(&DepthObstacleNode::lidarCallback, this, std::placeholders::_1));

    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    if (!voxel_mode_) {
      scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(scan_topic, pub_qos);
    }
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic, pub_qos);
    clear_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      clear_cloud_topic, pub_qos);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      markers_topic, pub_qos);

    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&DepthObstacleNode::onParametersSet, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "depth_obstacle_node started | mode=%s depth=%s info=%s lidar=%s(filter=%s,r=%.2f+%.2f*d,behind=%s) -> "
      "points=%s clear_points=%s scan=%s | "
      "height=[%.3f, %.3f]m gnd_fit=%s(band=%.2fm,tilt<=%.1fdeg,off<=%.2fm) dist=[%.2f, %.2f]m lateral=+-%.2fm "
      "frame_stride=%d pixel_stride=%d clear_stride=%d voxel=%.3fm min_pts=%d min_nbrs=%d max_jump=%.2fm",
      voxel_mode_ ? "voxel_dual_cloud" : "2d_scan",
      depth_topic.c_str(), info_topic.c_str(), params_.lidar_scan_topic.c_str(),
      params_.enable_lidar_filter ? "on" : "off",
      params_.lidar_match_radius, params_.lidar_match_range_scale,
      params_.lidar_suppress_behind ? "on" : "off",
      cloud_topic.c_str(), clear_cloud_topic.c_str(),
      voxel_mode_ ? "off" : scan_topic.c_str(),
      params_.min_obstacle_height, params_.max_obstacle_height,
      params_.enable_ground_plane_fit ? "on" : "off",
      params_.ground_fit_band_m, params_.ground_fit_max_tilt_deg, params_.ground_fit_max_offset_m,
      params_.min_obstacle_distance, params_.max_obstacle_distance,
      params_.max_lateral_distance, params_.frame_stride, params_.pixel_stride,
      params_.clear_pixel_stride, params_.voxel_size, params_.min_points_per_cell,
      params_.min_neighbors_per_cell, params_.max_depth_jump_m);
  }

private:
  // 声明并加载所有 ROS 2 参数
  void declareAndLoadParameters()
  {
    this->declare_parameter<std::string>("depth_image_topic", "/camera/depth/image_raw");
    this->declare_parameter<std::string>("camera_info_topic", "/camera/depth/camera_info");
    this->declare_parameter<std::string>("output_scan_topic", "/visual_obstacle/scan");
    this->declare_parameter<std::string>("output_points_topic", "/visual_obstacle/points");
    this->declare_parameter<std::string>(
      "output_clear_points_topic", "/visual_obstacle/clear_points");
    this->declare_parameter<std::string>("output_markers_topic", "/visual_obstacle/markers");
    this->declare_parameter<bool>("use_best_effort_qos", false);
    params_.voxel_mode = this->declare_parameter<bool>("voxel_mode", params_.voxel_mode);

    params_.target_frame = this->declare_parameter<std::string>("target_frame", params_.target_frame);
    params_.scan_frame = this->declare_parameter<std::string>("scan_frame", params_.scan_frame);
    params_.camera_optical_frame_override = this->declare_parameter<std::string>(
      "camera_optical_frame_override", params_.camera_optical_frame_override);
    params_.publish_scan_frame_tf = this->declare_parameter<bool>(
      "publish_scan_frame_tf", params_.publish_scan_frame_tf);

    params_.publish_camera_extrinsic_tf = this->declare_parameter<bool>(
      "publish_camera_extrinsic_tf", params_.publish_camera_extrinsic_tf);
    params_.camera_parent_frame = this->declare_parameter<std::string>(
      "camera_parent_frame", params_.camera_parent_frame);
    params_.camera_child_frame = this->declare_parameter<std::string>(
      "camera_child_frame", params_.camera_child_frame);
    params_.camera_xyz = this->declare_parameter<std::vector<double>>(
      "camera_xyz", params_.camera_xyz);
    params_.camera_rpy = this->declare_parameter<std::vector<double>>(
      "camera_rpy", params_.camera_rpy);

    params_.min_obstacle_height = this->declare_parameter<double>(
      "min_obstacle_height", params_.min_obstacle_height);
    params_.max_obstacle_height = this->declare_parameter<double>(
      "max_obstacle_height", params_.max_obstacle_height);
    params_.ground_slope_tolerance = this->declare_parameter<double>(
      "ground_slope_tolerance", params_.ground_slope_tolerance);
    params_.min_ground_height = this->declare_parameter<double>(
      "min_ground_height", params_.min_ground_height);

    params_.enable_ground_plane_fit = this->declare_parameter<bool>(
      "enable_ground_plane_fit", params_.enable_ground_plane_fit);
    params_.ground_fit_band_m = this->declare_parameter<double>(
      "ground_fit_band_m", params_.ground_fit_band_m);
    params_.ground_fit_max_tilt_deg = this->declare_parameter<double>(
      "ground_fit_max_tilt_deg", params_.ground_fit_max_tilt_deg);
    params_.ground_fit_max_offset_m = this->declare_parameter<double>(
      "ground_fit_max_offset_m", params_.ground_fit_max_offset_m);
    params_.ground_fit_inlier_threshold = this->declare_parameter<double>(
      "ground_fit_inlier_threshold", params_.ground_fit_inlier_threshold);
    params_.ground_fit_min_inliers = this->declare_parameter<int>(
      "ground_fit_min_inliers", params_.ground_fit_min_inliers);
    params_.ground_fit_smoothing_alpha = this->declare_parameter<double>(
      "ground_fit_smoothing_alpha", params_.ground_fit_smoothing_alpha);

    params_.min_obstacle_distance = this->declare_parameter<double>(
      "min_obstacle_distance", params_.min_obstacle_distance);
    params_.max_obstacle_distance = this->declare_parameter<double>(
      "max_obstacle_distance", params_.max_obstacle_distance);
    params_.min_depth_raw = this->declare_parameter<double>(
      "min_depth_raw", params_.min_depth_raw);
    params_.max_depth_raw = this->declare_parameter<double>(
      "max_depth_raw", params_.max_depth_raw);
    params_.max_lateral_distance = this->declare_parameter<double>(
      "max_lateral_distance", params_.max_lateral_distance);
    params_.use_custom_fov = this->declare_parameter<bool>(
      "use_custom_fov", params_.use_custom_fov);
    params_.fov_min_angle_deg = this->declare_parameter<double>(
      "fov_min_angle_deg", params_.fov_min_angle_deg);
    params_.fov_max_angle_deg = this->declare_parameter<double>(
      "fov_max_angle_deg", params_.fov_max_angle_deg);

    params_.frame_stride = std::max(
      1, static_cast<int>(this->declare_parameter<int>("frame_stride", params_.frame_stride)));
    params_.pixel_stride = this->declare_parameter<int>("pixel_stride", params_.pixel_stride);
    params_.roi_top_ratio = this->declare_parameter<double>("roi_top_ratio", params_.roi_top_ratio);
    params_.roi_bottom_ratio = this->declare_parameter<double>(
      "roi_bottom_ratio", params_.roi_bottom_ratio);
    params_.roi_left_ratio = this->declare_parameter<double>(
      "roi_left_ratio", params_.roi_left_ratio);
    params_.roi_right_ratio = this->declare_parameter<double>(
      "roi_right_ratio", params_.roi_right_ratio);
    params_.voxel_size = this->declare_parameter<double>("voxel_size", params_.voxel_size);
    params_.min_points_per_cell = this->declare_parameter<int>(
      "min_points_per_cell", params_.min_points_per_cell);
    params_.min_neighbors_per_cell = this->declare_parameter<int>(
      "min_neighbors_per_cell", params_.min_neighbors_per_cell);
    params_.max_depth_jump_m = this->declare_parameter<double>(
      "max_depth_jump_m", params_.max_depth_jump_m);
    params_.min_ground_points_per_beam = this->declare_parameter<int>(
      "min_ground_points_per_beam", params_.min_ground_points_per_beam);

    params_.scan_angle_increment_deg = this->declare_parameter<double>(
      "scan_angle_increment_deg", params_.scan_angle_increment_deg);
    params_.scan_range_min = this->declare_parameter<double>(
      "scan_range_min", params_.scan_range_min);
    params_.scan_range_max = this->declare_parameter<double>(
      "scan_range_max", params_.scan_range_max);
    params_.clear_free_space = this->declare_parameter<bool>(
      "clear_free_space", params_.clear_free_space);

    params_.enable_lidar_filter = this->declare_parameter<bool>(
      "enable_lidar_filter", params_.enable_lidar_filter);
    params_.lidar_scan_topic = this->declare_parameter<std::string>(
      "lidar_scan_topic", params_.lidar_scan_topic);
    params_.lidar_use_best_effort_qos = this->declare_parameter<bool>(
      "lidar_use_best_effort_qos", params_.lidar_use_best_effort_qos);
    params_.lidar_match_radius = this->declare_parameter<double>(
      "lidar_match_radius", params_.lidar_match_radius);
    params_.lidar_match_range_scale = this->declare_parameter<double>(
      "lidar_match_range_scale", params_.lidar_match_range_scale);
    params_.lidar_suppress_behind = this->declare_parameter<bool>(
      "lidar_suppress_behind", params_.lidar_suppress_behind);
    params_.lidar_max_age_sec = this->declare_parameter<double>(
      "lidar_max_age_sec", params_.lidar_max_age_sec);
    params_.clear_pixel_stride = this->declare_parameter<int>(
      "clear_pixel_stride", params_.clear_pixel_stride);
    params_.clear_endpoint_backoff_m = this->declare_parameter<double>(
      "clear_endpoint_backoff_m", params_.clear_endpoint_backoff_m);

    params_.depth_unit_scale = this->declare_parameter<double>(
      "depth_unit_scale", params_.depth_unit_scale);
    params_.publish_pointcloud = this->declare_parameter<bool>(
      "publish_pointcloud", params_.publish_pointcloud);
    params_.publish_markers = this->declare_parameter<bool>(
      "publish_markers", params_.publish_markers);
    params_.tf_lookup_timeout_sec = this->declare_parameter<double>(
      "tf_lookup_timeout_sec", params_.tf_lookup_timeout_sec);
  }

  // 在线热调参回调：校验通过后实时生效，无需重启节点
  rcl_interfaces::msg::SetParametersResult onParametersSet(
    const std::vector<rclcpp::Parameter> & updates)
  {
    std::lock_guard<std::mutex> lock(param_mutex_);
    Params next = params_;
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & p : updates) {
      const auto & name = p.get_name();
      if (name == "target_frame") {
        next.target_frame = p.as_string();
      } else if (name == "scan_frame") {
        next.scan_frame = p.as_string();
      } else if (name == "camera_optical_frame_override") {
        next.camera_optical_frame_override = p.as_string();
      } else if (name == "publish_scan_frame_tf") {
        next.publish_scan_frame_tf = p.as_bool();
      } else if (name == "min_obstacle_height") {
        next.min_obstacle_height = p.as_double();
      } else if (name == "max_obstacle_height") {
        next.max_obstacle_height = p.as_double();
      } else if (name == "ground_slope_tolerance") {
        next.ground_slope_tolerance = p.as_double();
      } else if (name == "min_ground_height") {
        next.min_ground_height = p.as_double();
      } else if (name == "enable_ground_plane_fit") {
        next.enable_ground_plane_fit = p.as_bool();
      } else if (name == "ground_fit_band_m") {
        next.ground_fit_band_m = p.as_double();
      } else if (name == "ground_fit_max_tilt_deg") {
        next.ground_fit_max_tilt_deg = p.as_double();
      } else if (name == "ground_fit_max_offset_m") {
        next.ground_fit_max_offset_m = p.as_double();
      } else if (name == "ground_fit_inlier_threshold") {
        next.ground_fit_inlier_threshold = p.as_double();
      } else if (name == "ground_fit_min_inliers") {
        next.ground_fit_min_inliers = static_cast<int>(p.as_int());
      } else if (name == "ground_fit_smoothing_alpha") {
        next.ground_fit_smoothing_alpha = p.as_double();
      } else if (name == "min_obstacle_distance") {
        next.min_obstacle_distance = p.as_double();
      } else if (name == "max_obstacle_distance") {
        next.max_obstacle_distance = p.as_double();
      } else if (name == "min_depth_raw") {
        next.min_depth_raw = p.as_double();
      } else if (name == "max_depth_raw") {
        next.max_depth_raw = p.as_double();
      } else if (name == "max_lateral_distance") {
        next.max_lateral_distance = p.as_double();
      } else if (name == "use_custom_fov") {
        next.use_custom_fov = p.as_bool();
      } else if (name == "fov_min_angle_deg") {
        next.fov_min_angle_deg = p.as_double();
      } else if (name == "fov_max_angle_deg") {
        next.fov_max_angle_deg = p.as_double();
      } else if (name == "frame_stride") {
        next.frame_stride = static_cast<int>(p.as_int());
      } else if (name == "pixel_stride") {
        next.pixel_stride = static_cast<int>(p.as_int());
      } else if (name == "roi_top_ratio") {
        next.roi_top_ratio = p.as_double();
      } else if (name == "roi_bottom_ratio") {
        next.roi_bottom_ratio = p.as_double();
      } else if (name == "roi_left_ratio") {
        next.roi_left_ratio = p.as_double();
      } else if (name == "roi_right_ratio") {
        next.roi_right_ratio = p.as_double();
      } else if (name == "voxel_size") {
        next.voxel_size = p.as_double();
      } else if (name == "min_points_per_cell") {
        next.min_points_per_cell = static_cast<int>(p.as_int());
      } else if (name == "min_neighbors_per_cell") {
        next.min_neighbors_per_cell = static_cast<int>(p.as_int());
      } else if (name == "max_depth_jump_m") {
        next.max_depth_jump_m = p.as_double();
      } else if (name == "min_ground_points_per_beam") {
        next.min_ground_points_per_beam = static_cast<int>(p.as_int());
      } else if (name == "scan_angle_increment_deg") {
        next.scan_angle_increment_deg = p.as_double();
      } else if (name == "scan_range_min") {
        next.scan_range_min = p.as_double();
      } else if (name == "scan_range_max") {
        next.scan_range_max = p.as_double();
      } else if (name == "clear_free_space") {
        next.clear_free_space = p.as_bool();
      } else if (name == "enable_lidar_filter") {
        next.enable_lidar_filter = p.as_bool();
      } else if (name == "lidar_match_radius") {
        next.lidar_match_radius = p.as_double();
      } else if (name == "lidar_match_range_scale") {
        next.lidar_match_range_scale = p.as_double();
      } else if (name == "lidar_suppress_behind") {
        next.lidar_suppress_behind = p.as_bool();
      } else if (name == "lidar_max_age_sec") {
        next.lidar_max_age_sec = p.as_double();
      } else if (name == "clear_pixel_stride") {
        next.clear_pixel_stride = static_cast<int>(p.as_int());
      } else if (name == "clear_endpoint_backoff_m") {
        next.clear_endpoint_backoff_m = p.as_double();
      } else if (name == "depth_unit_scale") {
        next.depth_unit_scale = p.as_double();
      } else if (name == "publish_pointcloud") {
        next.publish_pointcloud = p.as_bool();
      } else if (name == "publish_markers") {
        next.publish_markers = p.as_bool();
      } else if (name == "tf_lookup_timeout_sec") {
        next.tf_lookup_timeout_sec = p.as_double();
      }
    }

    if (next.min_obstacle_height >= next.max_obstacle_height) {
      result.successful = false;
      result.reason = "min_obstacle_height must be < max_obstacle_height";
      return result;
    }
    if (next.min_obstacle_distance < 0.0 ||
      next.min_obstacle_distance >= next.max_obstacle_distance)
    {
      result.successful = false;
      result.reason = "min_obstacle_distance must be >= 0 and < max_obstacle_distance";
      return result;
    }
    if (next.frame_stride < 1 || next.pixel_stride < 1 || next.clear_pixel_stride < 1 ||
      next.clear_endpoint_backoff_m < 0.0 || next.clear_endpoint_backoff_m > 0.5 ||
      next.voxel_size <= 0.005 || next.min_points_per_cell < 1 ||
      next.min_ground_points_per_beam < 1 || next.min_neighbors_per_cell < 0 ||
      next.min_neighbors_per_cell > 8 || next.max_depth_jump_m < 0.0)
    {
      result.successful = false;
      result.reason =
        "frame_stride>=1, pixel_stride>=1, clear_pixel_stride>=1, clear_endpoint_backoff_m in [0,0.5], "
        "voxel_size>0.005, min_points_per_cell>=1, min_ground_points_per_beam>=1, "
        "min_neighbors_per_cell in [0,8], max_depth_jump_m>=0 required";
      return result;
    }
    if (next.min_depth_raw < 0.0 || next.min_depth_raw >= next.max_depth_raw) {
      result.successful = false;
      result.reason = "min_depth_raw must be >= 0 and < max_depth_raw";
      return result;
    }
    if (next.max_lateral_distance <= 0.0 || next.depth_unit_scale <= 0.0 ||
      next.tf_lookup_timeout_sec < 0.0)
    {
      result.successful = false;
      result.reason = "max_lateral_distance>0, depth_unit_scale>0, tf_lookup_timeout_sec>=0 required";
      return result;
    }
    if (next.roi_left_ratio < 0.0 || next.roi_right_ratio > 1.0 ||
      next.roi_left_ratio >= next.roi_right_ratio ||
      next.roi_top_ratio < 0.0 || next.roi_bottom_ratio > 1.0 ||
      next.roi_top_ratio >= next.roi_bottom_ratio)
    {
      result.successful = false;
      result.reason = "ROI ratios must satisfy 0 <= start < end <= 1";
      return result;
    }
    if (next.scan_angle_increment_deg <= 0.05 || next.scan_angle_increment_deg > 10.0) {
      result.successful = false;
      result.reason = "scan_angle_increment_deg must be in (0.05, 10.0]";
      return result;
    }
    if (next.fov_min_angle_deg >= next.fov_max_angle_deg) {
      result.successful = false;
      result.reason = "fov_min_angle_deg must be < fov_max_angle_deg";
      return result;
    }
    if (next.lidar_match_radius < 0.0 || next.lidar_match_range_scale < 0.0 ||
      next.lidar_max_age_sec <= 0.0)
    {
      result.successful = false;
      result.reason =
        "lidar_match_radius>=0, lidar_match_range_scale>=0, lidar_max_age_sec>0 required";
      return result;
    }
    if (next.ground_fit_band_m <= 0.02 || next.ground_fit_max_tilt_deg <= 0.0 ||
      next.ground_fit_max_tilt_deg > 25.0 || next.ground_fit_max_offset_m <= 0.0 ||
      next.ground_fit_inlier_threshold <= 0.002 || next.ground_fit_min_inliers < 20 ||
      next.ground_fit_smoothing_alpha <= 0.0 || next.ground_fit_smoothing_alpha > 1.0)
    {
      result.successful = false;
      result.reason =
        "ground_fit_band_m>0.02, tilt in (0,25], offset>0, inlier_thresh>0.002, "
        "min_inliers>=20, alpha in (0,1] required";
      return result;
    }

    params_ = next;
    RCLCPP_INFO(
      this->get_logger(),
      "Updated params: height=[%.3f, %.3f]m gnd_fit=%s dist=[%.2f, %.2f]m lateral=+-%.2fm "
      "slope=%.4f voxel=%.3fm min_pts=%d min_nbrs=%d max_jump=%.2fm "
      "lidar_filter=%s(r=%.2f+%.2f*d,behind=%s) frame_stride=%d pixel_stride=%d",
      params_.min_obstacle_height, params_.max_obstacle_height,
      params_.enable_ground_plane_fit ? "on" : "off",
      params_.min_obstacle_distance, params_.max_obstacle_distance,
      params_.max_lateral_distance, params_.ground_slope_tolerance,
      params_.voxel_size, params_.min_points_per_cell,
      params_.min_neighbors_per_cell, params_.max_depth_jump_m,
      params_.enable_lidar_filter ? "on" : "off",
      params_.lidar_match_radius, params_.lidar_match_range_scale,
      params_.lidar_suppress_behind ? "on" : "off",
      params_.frame_stride, params_.pixel_stride);
    return result;
  }

  // 相机内参回调：缓存焦距 (fx, fy) 与主点 (cx, cy)
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    const double fx = msg->k[0];
    const double fy = msg->k[4];
    const double cx = msg->k[2];
    const double cy = msg->k[5];
    if (fx <= 0.0 || fy <= 0.0 || msg->width == 0 || msg->height == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(info_mutex_);
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
    info_width_ = msg->width;
    info_height_ = msg->height;
    info_frame_id_ = msg->header.frame_id;
    has_camera_info_ = true;
  }

  // 单线激光雷达回调：缓存最新一帧扫描用于方案 A 激光辅助去重
  void lidarCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(lidar_mutex_);
    latest_lidar_ = msg;
    lidar_recv_time_ = this->get_clock()->now();
  }

  // 可选发布相机外参静态 TF（实车免改原工程 robot_tf.yaml）
  void maybePublishCameraExtrinsicTf()
  {
    if (!params_.publish_camera_extrinsic_tf) {
      return;
    }
    if (params_.camera_xyz.size() != 3 || params_.camera_rpy.size() != 3) {
      RCLCPP_ERROR(
        this->get_logger(),
        "publish_camera_extrinsic_tf is true but camera_xyz / camera_rpy must each have 3 values!");
      return;
    }
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = this->get_clock()->now();
    tf_msg.header.frame_id = params_.camera_parent_frame;
    tf_msg.child_frame_id = params_.camera_child_frame;
    tf_msg.transform.translation.x = params_.camera_xyz[0];
    tf_msg.transform.translation.y = params_.camera_xyz[1];
    tf_msg.transform.translation.z = params_.camera_xyz[2];
    tf2::Quaternion q;
    q.setRPY(params_.camera_rpy[0], params_.camera_rpy[1], params_.camera_rpy[2]);
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    static_tf_broadcaster_->sendTransform(tf_msg);

    RCLCPP_INFO(
      this->get_logger(),
      "Published decoupled camera extrinsic TF %s -> %s xyz=[%.3f, %.3f, %.3f] rpy=[%.3f, %.3f, %.3f]",
      params_.camera_parent_frame.c_str(), params_.camera_child_frame.c_str(),
      params_.camera_xyz[0], params_.camera_xyz[1], params_.camera_xyz[2],
      params_.camera_rpy[0], params_.camera_rpy[1], params_.camera_rpy[2]);
  }

  // 发布 target_frame -> visual_scan_frame 静态 TF（相机在地面的水平投影坐标系）
  void maybePublishScanFrameTf(
    const Params & cfg,
    const rclcpp::Time & stamp,
    double cam_x,
    double cam_y,
    double cam_yaw)
  {
    if (!cfg.publish_scan_frame_tf) {
      return;
    }
    if (scan_tf_published_ &&
      last_tf_target_frame_ == cfg.target_frame &&
      last_tf_scan_frame_ == cfg.scan_frame &&
      std::abs(cam_x - last_cam_x_) < 1e-3 &&
      std::abs(cam_y - last_cam_y_) < 1e-3 &&
      std::abs(cam_yaw - last_cam_yaw_) < 1e-3)
    {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = cfg.target_frame;
    tf_msg.child_frame_id = cfg.scan_frame;
    tf_msg.transform.translation.x = cam_x;
    tf_msg.transform.translation.y = cam_y;
    tf_msg.transform.translation.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, cam_yaw);
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();

    static_tf_broadcaster_->sendTransform(tf_msg);

    scan_tf_published_ = true;
    last_tf_target_frame_ = cfg.target_frame;
    last_tf_scan_frame_ = cfg.scan_frame;
    last_cam_x_ = cam_x;
    last_cam_y_ = cam_y;
    last_cam_yaw_ = cam_yaw;

    RCLCPP_INFO(
      this->get_logger(),
      "Published static TF %s -> %s (x=%.3f, y=%.3f, z=0.000, yaw=%.3f rad)",
      cfg.target_frame.c_str(), cfg.scan_frame.c_str(), cam_x, cam_y, cam_yaw);
  }

  // 深度图主回调：解码 -> TF 反投影 -> 高度/距离过滤 -> 柱体素去噪 -> 生成扫描与点云
  void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    uint32_t info_w = 0, info_h = 0;
    std::string info_frame;
    {
      std::lock_guard<std::mutex> lock(info_mutex_);
      if (!has_camera_info_) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 3000,
          "Waiting for camera_info...");
        return;
      }
      fx = fx_;
      fy = fy_;
      cx = cx_;
      cy = cy_;
      info_w = info_width_;
      info_h = info_height_;
      info_frame = info_frame_id_;
    }

    Params cfg;
    {
      std::lock_guard<std::mutex> lock(param_mutex_);
      cfg = params_;
    }

    // 帧级降频：frame_stride = 1 时每帧都处理；= N 时每 N 帧处理 1 帧，跳过帧直接返回零算力开销
    const uint64_t frame_idx = frame_counter_++;
    if (cfg.frame_stride > 1 && (frame_idx % static_cast<uint64_t>(cfg.frame_stride)) != 0) {
      return;
    }

    // [1/6] 编码格式与数据缓冲区边界校验（防止异常/截断深度帧越界访问）
    const bool is_16u = (msg->encoding == "16UC1" || msg->encoding == "mono16");
    const bool is_32f = (msg->encoding == "32FC1");
    if (!is_16u && !is_32f) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Unsupported depth image encoding: '%s' (expected 16UC1 or 32FC1)",
        msg->encoding.c_str());
      return;
    }
    const size_t elem_size = is_16u ? sizeof(uint16_t) : sizeof(float);
    if (msg->width == 0 || msg->height == 0 ||
      msg->step < static_cast<size_t>(msg->width) * elem_size ||
      msg->data.size() < static_cast<size_t>(msg->height) * msg->step)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Invalid or truncated depth image buffer (%ux%u, step=%u, bytes=%zu)",
        msg->width, msg->height, msg->step, msg->data.size());
      return;
    }

    // [2/6] 查询相机光学坐标系 -> 地面参考系（target_frame）TF，并发布水平扫描坐标系
    std::string optical_frame = cfg.camera_optical_frame_override;
    if (optical_frame.empty()) {
      optical_frame = msg->header.frame_id.empty() ? info_frame : msg->header.frame_id;
    }
    if (optical_frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Depth image has empty frame_id and camera_optical_frame_override is not set.");
      return;
    }

    geometry_msgs::msg::TransformStamped tf_cam_to_base;
    try {
      tf_cam_to_base = tf_buffer_->lookupTransform(
        cfg.target_frame, optical_frame, tf2::TimePointZero,
        tf2::durationFromSec(cfg.tf_lookup_timeout_sec));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "TF lookup %s <- %s failed: %s",
        cfg.target_frame.c_str(), optical_frame.c_str(), ex.what());
      return;
    }

    const auto & tr = tf_cam_to_base.transform.translation;
    const auto & rq = tf_cam_to_base.transform.rotation;
    tf2::Matrix3x3 rot(tf2::Quaternion(rq.x, rq.y, rq.z, rq.w));
    const double r00 = rot[0][0], r01 = rot[0][1], r02 = rot[0][2];
    const double r10 = rot[1][0], r11 = rot[1][1], r12 = rot[1][2];
    const double r20 = rot[2][0], r21 = rot[2][1], r22 = rot[2][2];
    const double tx = tr.x;
    const double ty = tr.y;
    const double tz = tr.z;

    // 将相机光轴 +Z 投影到地面水平 XY 平面，求出 visual_scan_frame 的水平朝向角 cam_yaw
    const double fwd_x = r02;
    const double fwd_y = r12;
    const double cam_yaw = (std::hypot(fwd_x, fwd_y) > 1e-4) ? std::atan2(fwd_y, fwd_x) : 0.0;
    const double cos_yaw = std::cos(cam_yaw);
    const double sin_yaw = std::sin(cam_yaw);

    maybePublishScanFrameTf(cfg, msg->header.stamp, tx, ty, cam_yaw);

    // 若深度图分辨率与 CameraInfo 声明不一致，按比例缩放相机内参
    const double scale_x = static_cast<double>(msg->width) / static_cast<double>(info_w);
    const double scale_y = static_cast<double>(msg->height) / static_cast<double>(info_h);
    const double inv_fx = 1.0 / (fx * scale_x);
    const double inv_fy = 1.0 / (fy * scale_y);
    const double scx = cx * scale_x;
    const double scy = cy * scale_y;

    // 计算虚拟 LaserScan 的水平角范围（位于 visual_scan_frame 下）
    constexpr double kDegToRad = M_PI / 180.0;
    double angle_min = 0.0;
    double angle_max = 0.0;
    if (cfg.use_custom_fov) {
      angle_min = cfg.fov_min_angle_deg * kDegToRad;
      angle_max = cfg.fov_max_angle_deg * kDegToRad;
    } else {
      // 图像右边缘 u = width - 1 对应负角度（右侧），左边缘 u = 0 对应正角度（左侧）
      angle_min = -std::atan2((static_cast<double>(msg->width) - scx) * inv_fx, 1.0);
      angle_max = std::atan2(scx * inv_fx, 1.0);
    }

    const double angle_inc = cfg.scan_angle_increment_deg * kDegToRad;
    const int num_beams = std::max(
      2, static_cast<int>(std::floor((angle_max - angle_min) / angle_inc)) + 1);
    const double inv_angle_inc = 1.0 / angle_inc;

    // [3/6] 准备虚拟 LaserScan 角度网格并复用帧缓存（避免高频重复堆分配）
    clear_votes_.assign(static_cast<size_t>(num_beams), 0);
    const bool need_cloud = cfg.publish_pointcloud && cloud_pub_->get_subscription_count() > 0;
    columns_.clear();
    voxels_.clear();

    const uint32_t u_start = static_cast<uint32_t>(
      std::clamp(cfg.roi_left_ratio, 0.0, 1.0) * msg->width);
    const uint32_t u_end = static_cast<uint32_t>(
      std::clamp(cfg.roi_right_ratio, 0.0, 1.0) * msg->width);
    const uint32_t v_start = static_cast<uint32_t>(
      std::clamp(cfg.roi_top_ratio, 0.0, 1.0) * msg->height);
    const uint32_t v_end = static_cast<uint32_t>(
      std::clamp(cfg.roi_bottom_ratio, 0.0, 1.0) * msg->height);
    const uint32_t stride = static_cast<uint32_t>(std::max(1, cfg.pixel_stride));
    const double inv_voxel = 1.0 / cfg.voxel_size;

    const uint8_t * data_ptr = msg->data.data();
    const size_t row_step = msg->step;

    // 投影方向只依赖采样位置、相机内参、旋转和扫描角网格。平移每帧单独应用。
    const std::array<double, 22> geometry{
      inv_fx, inv_fy, scx, scy, r00, r01, r02, r10, r11, r12, r20, r21, r22,
      angle_min, inv_angle_inc, double(num_beams), double(u_start), double(u_end),
      double(v_start), double(v_end), double(stride), angle_max};
    if (geometry != geometry_) {
      rays_.clear();
      const auto samples = [stride](size_t start, size_t end) -> size_t {
          return end > start ? 1 + (end - start - 1) / stride : 0;
        };
      rays_.reserve(samples(u_start, u_end) * samples(v_start, v_end));
      for (uint32_t v = v_start; v < v_end; v += stride) {
        const double ny = (v - scy) * inv_fy;
        for (uint32_t u = u_start; u < u_end; u += stride) {
          const double nx = (u - scx) * inv_fx;
          const double dx = r00 * nx + r01 * ny + r02;
          const double dy = r10 * nx + r11 * ny + r12;
          const double dz = r20 * nx + r21 * ny + r22;
          const double xs = cos_yaw * dx + sin_yaw * dy;
          const double ys = -sin_yaw * dx + cos_yaw * dy;
          const double bearing = std::atan2(ys, xs);
          const double idx = std::floor((bearing - angle_min) * inv_angle_inc);
          const int beam = xs > 0 && idx >= 0 && idx < num_beams ? static_cast<int>(idx) : -1;
          rays_.push_back({dx, dy, dz, ys, std::hypot(xs, ys), bearing, beam,
            xs > 1e-3 && dz <= 0.15});
        }
      }
      geometry_ = geometry;
    }

    // [3b/6] 受约束地面平面拟合：仅用 TF 地面先验带内降采样点做快速 RANSAC + 3x3 最小二乘，
    //        严格约束法向倾角与原点偏移并做 EMA 平滑；内点不足时沿用上次平滑平面（或回退 z=0）。
    double gp_nx = 0.0, gp_ny = 0.0, gp_nz = 1.0, gp_d = 0.0;
    bool gp_valid = false;
    if (cfg.enable_ground_plane_fit) {
      const size_t n_u_samples = (u_end > u_start) ? (1 + (u_end - u_start - 1) / stride) : 0;
      const size_t n_v_samples = (v_end > v_start) ? (1 + (v_end - v_start - 1) / stride) : 0;
      const size_t g_step = 3;  // 在已降采样网格上再隔 3 点采样（总步长约 6px），兼顾精度与 <0.5ms 速度
      ground_cands_.clear();
      ground_cands_.reserve((n_u_samples / g_step + 1) * (n_v_samples / g_step + 1));

      const double g_min_d = std::max(cfg.min_obstacle_distance, 0.35);
      const double g_max_d = std::min(cfg.max_obstacle_distance, 4.5);
      for (size_t sv = 0; sv < n_v_samples; sv += g_step) {
        const uint32_t v = v_start + static_cast<uint32_t>(sv) * stride;
        const uint8_t * row_ptr = data_ptr + static_cast<size_t>(v) * row_step;
        const size_t row_base = sv * n_u_samples;
        for (size_t su = 0; su < n_u_samples; su += g_step) {
          const uint32_t u = u_start + static_cast<uint32_t>(su) * stride;
          const auto & ray = rays_[row_base + su];
          if (ray.beam < 0) {
            continue;
          }
          double depth_m = 0.0;
          if (is_16u) {
            uint16_t raw = 0;
            std::memcpy(&raw, row_ptr + static_cast<size_t>(u) * sizeof(uint16_t), sizeof(uint16_t));
            if (raw == 0) {
              continue;
            }
            depth_m = static_cast<double>(raw) * cfg.depth_unit_scale;
          } else {
            float raw = 0.0f;
            std::memcpy(&raw, row_ptr + static_cast<size_t>(u) * sizeof(float), sizeof(float));
            if (!(raw > 0.0f) || std::isinf(raw)) {
              continue;
            }
            depth_m = raw;
          }
          if (depth_m < cfg.min_depth_raw || depth_m > cfg.max_depth_raw) {
            continue;
          }
          const double dist = ray.horizontal * depth_m;
          if (dist < g_min_d || dist > g_max_d) {
            continue;
          }
          const double z = ray.dz * depth_m + tz;
          if (std::abs(z) > cfg.ground_fit_band_m) {
            continue;
          }
          ground_cands_.push_back({ray.dx * depth_m + tx, ray.dy * depth_m + ty, z});
        }
      }

      const size_t nc = ground_cands_.size();
      const double min_nz = std::cos(cfg.ground_fit_max_tilt_deg * kDegToRad);
      if (nc >= static_cast<size_t>(cfg.ground_fit_min_inliers)) {
        // 确定性伪随机 RANSAC（48 次迭代，先校验法向倾角与原点偏移再计内点，杜绝误拟合桌面/箱顶）
        uint64_t rng = 0x9e3779b97f4a7c15ULL ^ (nc * 2654435761ULL);
        auto nextIdx = [&]() -> size_t {
            rng ^= rng >> 12;
            rng ^= rng << 25;
            rng ^= rng >> 27;
            return static_cast<size_t>((rng * 2685821657736338717ULL) % nc);
          };

        double best_nx = 0.0, best_ny = 0.0, best_nz = 1.0, best_d = 0.0;
        size_t best_cnt = 0;
        for (int iter = 0; iter < 48; ++iter) {
          const size_t i0 = nextIdx();
          const size_t i1 = nextIdx();
          const size_t i2 = nextIdx();
          if (i0 == i1 || i1 == i2 || i0 == i2) {
            continue;
          }
          const auto & p0 = ground_cands_[i0];
          const auto & p1 = ground_cands_[i1];
          const auto & p2 = ground_cands_[i2];
          const double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
          const double vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
          double cnx = uy * vz - uz * vy;
          double cny = uz * vx - ux * vz;
          double cnz = ux * vy - uy * vx;
          const double norm = std::sqrt(cnx * cnx + cny * cny + cnz * cnz);
          if (norm < 1e-4) {
            continue;
          }
          const double inv_norm = (cnz >= 0.0 ? 1.0 : -1.0) / norm;
          cnx *= inv_norm;
          cny *= inv_norm;
          cnz *= inv_norm;
          if (cnz < min_nz) {
            continue;
          }
          const double cd = -(cnx * p0[0] + cny * p0[1] + cnz * p0[2]);
          if (std::abs(-cd / cnz) > cfg.ground_fit_max_offset_m) {
            continue;
          }
          size_t cnt = 0;
          for (const auto & pt : ground_cands_) {
            if (std::abs(cnx * pt[0] + cny * pt[1] + cnz * pt[2] + cd) <=
              cfg.ground_fit_inlier_threshold)
            {
              ++cnt;
            }
          }
          if (cnt > best_cnt) {
            best_cnt = cnt;
            best_nx = cnx;
            best_ny = cny;
            best_nz = cnz;
            best_d = cd;
          }
        }

        // 用全部内点做 3x3 最小二乘精修 z = a*x + b*y + c
        if (best_cnt >= static_cast<size_t>(cfg.ground_fit_min_inliers)) {
          double sxx = 0.0, sxy = 0.0, sx = 0.0;
          double syy = 0.0, sy = 0.0, sw = 0.0;
          double sxz = 0.0, syz = 0.0, sz = 0.0;
          for (const auto & pt : ground_cands_) {
            if (std::abs(best_nx * pt[0] + best_ny * pt[1] + best_nz * pt[2] + best_d) <=
              cfg.ground_fit_inlier_threshold)
            {
              const double px = pt[0], py = pt[1], pz = pt[2];
              sxx += px * px; sxy += px * py; sx += px;
              syy += py * py; sy += py; sw += 1.0;
              sxz += px * pz; syz += py * pz; sz += pz;
            }
          }
          // 克莱默法则求解 3x3 对称法方程
          auto det3 = [](double a00, double a01, double a02,
              double a10, double a11, double a12,
              double a20, double a21, double a22) -> double {
              return a00 * (a11 * a22 - a12 * a21) -
                     a01 * (a10 * a22 - a12 * a20) +
                     a02 * (a10 * a21 - a11 * a20);
            };
          const double D = det3(sxx, sxy, sx, sxy, syy, sy, sx, sy, sw);
          if (std::abs(D) > 1e-9) {
            const double a = det3(sxz, sxy, sx, syz, syy, sy, sz, sy, sw) / D;
            const double b = det3(sxx, sxz, sx, sxy, syz, sy, sx, sz, sw) / D;
            const double c = det3(sxx, sxy, sxz, sxy, syy, syz, sx, sy, sz) / D;
            const double inv_n = 1.0 / std::sqrt(a * a + b * b + 1.0);
            const double rnx = -a * inv_n;
            const double rny = -b * inv_n;
            const double rnz = inv_n;
            const double rd = -c * inv_n;
            if (rnz >= min_nz && std::abs(-rd / rnz) <= cfg.ground_fit_max_offset_m) {
              if (!has_ground_plane_) {
                gp_nx_ = rnx; gp_ny_ = rny; gp_nz_ = rnz; gp_d_ = rd;
                has_ground_plane_ = true;
              } else {
                const double alpha = cfg.ground_fit_smoothing_alpha;
                const double keep = 1.0 - alpha;
                double snx = keep * gp_nx_ + alpha * rnx;
                double sny = keep * gp_ny_ + alpha * rny;
                double snz = keep * gp_nz_ + alpha * rnz;
                const double sn = std::sqrt(snx * snx + sny * sny + snz * snz);
                if (sn > 1e-6) {
                  gp_nx_ = snx / sn;
                  gp_ny_ = sny / sn;
                  gp_nz_ = snz / sn;
                  gp_d_ = keep * gp_d_ + alpha * rd;
                }
              }
            }
          }
        }
      }
      if (has_ground_plane_) {
        gp_nx = gp_nx_;
        gp_ny = gp_ny_;
        gp_nz = gp_nz_;
        gp_d = gp_d_;
        gp_valid = true;
      }
    } else {
      has_ground_plane_ = false;
    }

    // [4/6] 深度解码、障碍柱统计与空地投票。
    size_t sample = 0;
    for (uint32_t v = v_start; v < v_end; v += stride) {
      const uint8_t * row_ptr = data_ptr + static_cast<size_t>(v) * row_step;
      for (uint32_t u = u_start; u < u_end; u += stride) {
        const auto & ray = rays_[sample++];
        const int b = ray.beam;
        if (b < 0) {
          continue;
        }
        double depth_m = 0.0;

        if (is_16u) {
          uint16_t raw = 0;
          std::memcpy(&raw, row_ptr + static_cast<size_t>(u) * sizeof(uint16_t), sizeof(uint16_t));
          if (raw == 0) {
            continue;
          }
          depth_m = static_cast<double>(raw) * cfg.depth_unit_scale;
        } else {
          float raw = 0.0f;
          std::memcpy(&raw, row_ptr + static_cast<size_t>(u) * sizeof(float), sizeof(float));
          if (!(raw > 0.0f)) {  // 同时剔除 NaN、零和负值
            continue;
          }
          if (std::isinf(raw)) {
            if (cfg.clear_free_space && ray.allow_inf) {
              ++clear_votes_[b];
            }
            continue;
          }
          depth_m = raw;
        }

        if (depth_m < cfg.min_depth_raw) {
          continue;
        }
        // 深度图 4 邻域跳变飞点滤除：要求至少 2 个邻域像素有效且与当前深度接近
        if (cfg.max_depth_jump_m > 0.0 && u > 0 && u + 1 < msg->width &&
          v > 0 && v + 1 < msg->height)
        {
          const double tol = std::max(cfg.max_depth_jump_m, 0.05 * depth_m);
          auto checkNbr = [&](uint32_t nu, uint32_t nv) -> bool {
              const uint8_t * nr = data_ptr + static_cast<size_t>(nv) * row_step;
              double nd = 0.0;
              if (is_16u) {
                uint16_t nraw = 0;
                std::memcpy(
                  &nraw, nr + static_cast<size_t>(nu) * sizeof(uint16_t), sizeof(uint16_t));
                if (nraw == 0) {
                  return false;
                }
                nd = static_cast<double>(nraw) * cfg.depth_unit_scale;
              } else {
                float nraw = 0.0f;
                std::memcpy(&nraw, nr + static_cast<size_t>(nu) * sizeof(float), sizeof(float));
                if (!(nraw > 0.0f) || std::isinf(nraw)) {
                  return false;
                }
                nd = nraw;
              }
              return std::abs(nd - depth_m) <= tol;
            };
          const int agree = (checkNbr(u - 1, v) ? 1 : 0) + (checkNbr(u + 1, v) ? 1 : 0) +
            (checkNbr(u, v - 1) ? 1 : 0) + (checkNbr(u, v + 1) ? 1 : 0);
          if (agree < 2) {
            continue;
          }
        }
        const double x = ray.dx * depth_m + tx;
        const double y = ray.dy * depth_m + ty;
        const double z = ray.dz * depth_m + tz;
        // 启用受约束地面平面拟合时，使用点到拟合地面的有符号高度 h 替代固定 TF 的 z
        const double h = gp_valid ? (gp_nx * x + gp_ny * y + gp_nz * z + gp_d) : z;
        // 所有有限深度（含超量程远景）都必须先通过高度边界检查。
        if (h < cfg.min_ground_height || h > cfg.max_obstacle_height) {
          continue;
        }
        const double dist = ray.horizontal * depth_m;
        const bool far = depth_m > cfg.max_depth_raw || dist > cfg.max_obstacle_distance;
        if (far) {
          if (cfg.clear_free_space) {
            ++clear_votes_[b];
          }
          continue;
        }
        // 检测范围内的地面点既不标障，也不参与清除投票。
        if (h < cfg.min_obstacle_height + cfg.ground_slope_tolerance * dist ||
          dist < cfg.min_obstacle_distance ||
          std::abs(ray.lateral * depth_m) > cfg.max_lateral_distance)
        {
          continue;
        }
        const auto ix = static_cast<int32_t>(std::floor(x * inv_voxel));
        const auto iy = static_cast<int32_t>(std::floor(y * inv_voxel));
        auto & col = columns_[ColKey{ix, iy}];
        ++col.count;
        col.first = std::min(col.first, b);
        col.last = std::max(col.last, b);
        col.nearest = std::min(col.nearest, dist);
        col.bearing_sum += ray.bearing;
        if (need_cloud) {
          const auto iz = static_cast<int32_t>(std::floor(z * inv_voxel));
          auto & acc = voxels_[VoxelKey{ix, iy, iz}];
          acc.sum_x += x;
          acc.sum_y += y;
          acc.sum_z += z;
          ++acc.count;
        }
      }
    }

    // [5/6] 按柱去噪，取最近点，扩展物理张角并覆盖实测射线。
    const float kNan = std::numeric_limits<float>::quiet_NaN();
    const float kInf = std::numeric_limits<float>::infinity();

    sensor_msgs::msg::LaserScan scan_msg;
    scan_msg.header.stamp = msg->header.stamp;
    scan_msg.header.frame_id = cfg.scan_frame;
    scan_msg.angle_min = static_cast<float>(angle_min);
    scan_msg.angle_max = static_cast<float>(angle_min + (num_beams - 1) * angle_inc);
    scan_msg.angle_increment = static_cast<float>(angle_inc);
    scan_msg.time_increment = 0.0f;
    scan_msg.scan_time = 0.1f;
    scan_msg.range_min = static_cast<float>(
      std::min(cfg.scan_range_min, cfg.min_obstacle_distance));
    scan_msg.range_max = static_cast<float>(
      std::max(cfg.scan_range_max, cfg.max_obstacle_distance + 2.0));
    scan_msg.ranges.assign(static_cast<size_t>(num_beams), kNan);

    // [5a/6] 方案 A：若启用激光辅助去重且 /scan 有效，将激光点投影至 target_frame 与 visual_scan_frame，
    //        标记已被激光覆盖（2D 邻域重合或位于同射线激光命中之后）的视觉柱。
    bool lidar_active = false;
    size_t lidar_suppressed_columns = 0;
    lidar_suppressed_beam_.assign(static_cast<size_t>(num_beams), 0);
    if (cfg.enable_lidar_filter) {
      sensor_msgs::msg::LaserScan::ConstSharedPtr lidar_msg;
      rclcpp::Time lidar_time(0, 0, this->get_clock()->get_clock_type());
      {
        std::lock_guard<std::mutex> lock(lidar_mutex_);
        lidar_msg = latest_lidar_;
        lidar_time = lidar_recv_time_;
      }

      if (!lidar_msg) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 10000,
          "enable_lidar_filter=true but no %s received yet; falling back to unfiltered visual output.",
          cfg.lidar_scan_topic.c_str());
      } else {
        const double age_sec = std::abs((this->get_clock()->now() - lidar_time).seconds());
        if (age_sec > cfg.lidar_max_age_sec) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "LiDAR scan on %s is stale (age=%.2fs > %.2fs); falling back to unfiltered visual output.",
            cfg.lidar_scan_topic.c_str(), age_sec, cfg.lidar_max_age_sec);
        } else if (!lidar_msg->header.frame_id.empty()) {
          try {
            const auto tf_lidar_to_base = tf_buffer_->lookupTransform(
              cfg.target_frame, lidar_msg->header.frame_id, tf2::TimePointZero,
              tf2::durationFromSec(cfg.tf_lookup_timeout_sec));
            const auto & ltr = tf_lidar_to_base.transform.translation;
            const auto & lrq = tf_lidar_to_base.transform.rotation;
            tf2::Matrix3x3 lrot(tf2::Quaternion(lrq.x, lrq.y, lrq.z, lrq.w));
            const double lr00 = lrot[0][0], lr01 = lrot[0][1];
            const double lr10 = lrot[1][0], lr11 = lrot[1][1];
            const double ltx = ltr.x, lty = ltr.y;

            const double max_tol =
              cfg.lidar_match_radius + cfg.lidar_match_range_scale * cfg.max_obstacle_distance;
            const double cell_size = std::max(0.10, max_tol);
            const double inv_cell = 1.0 / cell_size;
            const double keep_max_r = cfg.max_obstacle_distance + max_tol + 0.5;

            lidar_grid_.clear();
            lidar_beam_min_.assign(static_cast<size_t>(num_beams), kInf);

            const size_t n_rays = lidar_msg->ranges.size();
            for (size_t i = 0; i < n_rays; ++i) {
              const float r = lidar_msg->ranges[i];
              if (!std::isfinite(r) || r < lidar_msg->range_min || r > lidar_msg->range_max) {
                continue;
              }
              const double a = static_cast<double>(lidar_msg->angle_min) +
                static_cast<double>(i) * static_cast<double>(lidar_msg->angle_increment);
              const double plx = static_cast<double>(r) * std::cos(a);
              const double ply = static_cast<double>(r) * std::sin(a);
              const double bx = lr00 * plx + lr01 * ply + ltx;
              const double by = lr10 * plx + lr11 * ply + lty;

              // 投影到 visual_scan_frame 水平坐标系（复用当前帧相机水平位姿 tx, ty, cam_yaw）
              const double dvx = bx - tx;
              const double dvy = by - ty;
              const double xs_v = cos_yaw * dvx + sin_yaw * dvy;
              const double ys_v = -sin_yaw * dvx + cos_yaw * dvy;
              if (xs_v <= -max_tol) {
                continue;
              }
              const double r_v = std::hypot(xs_v, ys_v);
              if (r_v > keep_max_r) {
                continue;
              }

              const auto gx = static_cast<int32_t>(std::floor(bx * inv_cell));
              const auto gy = static_cast<int32_t>(std::floor(by * inv_cell));
              lidar_grid_[ColKey{gx, gy}].emplace_back(bx, by);

              if (xs_v > 1e-3) {
                const double bearing_v = std::atan2(ys_v, xs_v);
                const int bl = static_cast<int>(
                  std::floor((bearing_v - angle_min) * inv_angle_inc));
                if (bl >= 0 && bl < num_beams && r_v < lidar_beam_min_[bl]) {
                  lidar_beam_min_[bl] = static_cast<float>(r_v);
                }
              }
            }

            // 逐个有效视觉柱检查是否已被单线激光覆盖
            for (auto & entry : columns_) {
              auto & col = entry.second;
              if (col.count < cfg.min_points_per_cell) {
                continue;
              }
              bool matched = false;
              const double tol =
                cfg.lidar_match_radius + cfg.lidar_match_range_scale * col.nearest;
              if (tol > 0.0) {
                const double cx_col = (static_cast<double>(entry.first.ix) + 0.5) * cfg.voxel_size;
                const double cy_col = (static_cast<double>(entry.first.iy) + 0.5) * cfg.voxel_size;
                const double tol_sq = tol * tol;
                const auto gx = static_cast<int32_t>(std::floor(cx_col * inv_cell));
                const auto gy = static_cast<int32_t>(std::floor(cy_col * inv_cell));
                for (int32_t dx = -1; dx <= 1 && !matched; ++dx) {
                  for (int32_t dy = -1; dy <= 1 && !matched; ++dy) {
                    const auto it = lidar_grid_.find(ColKey{gx + dx, gy + dy});
                    if (it == lidar_grid_.end()) {
                      continue;
                    }
                    for (const auto & pt : it->second) {
                      const double ddx = cx_col - pt.first;
                      const double ddy = cy_col - pt.second;
                      if (ddx * ddx + ddy * ddy <= tol_sq) {
                        matched = true;
                        break;
                      }
                    }
                  }
                }
              }
              if (!matched && cfg.lidar_suppress_behind) {
                const double center = col.bearing_sum / col.count;
                const int cb = static_cast<int>(std::floor((center - angle_min) * inv_angle_inc));
                if (cb >= 0 && cb < num_beams && std::isfinite(lidar_beam_min_[cb]) &&
                  col.nearest >= static_cast<double>(lidar_beam_min_[cb]))
                {
                  matched = true;
                }
              }
              if (matched) {
                col.lidar_matched = true;
                ++lidar_suppressed_columns;
                const int slo = std::max(0, col.first);
                const int shi = std::min(num_beams - 1, col.last);
                for (int b = slo; b <= shi; ++b) {
                  lidar_suppressed_beam_[b] = 1;
                }
              }
            }
            lidar_active = true;
          } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(), *this->get_clock(), 3000,
              "TF lookup %s <- %s for LiDAR filter failed: %s",
              cfg.target_frame.c_str(), lidar_msg->header.frame_id.c_str(), ex.what());
          }
        }
      }
    }

    auto isKeptColumn = [&](const Column & col) -> bool {
        return col.count >= cfg.min_points_per_cell && !col.lidar_matched;
      };

    auto hasEnoughNeighbors = [&](const ColKey & key) -> bool {
        if (cfg.min_neighbors_per_cell <= 0) {
          return true;
        }
        int valid_nbrs = 0;
        for (int32_t dx = -1; dx <= 1; ++dx) {
          for (int32_t dy = -1; dy <= 1; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const auto it = columns_.find(ColKey{key.ix + dx, key.iy + dy});
            if (it != columns_.end() && isKeptColumn(it->second)) {
              if (++valid_nbrs >= cfg.min_neighbors_per_cell) {
                return true;
              }
            }
          }
        }
        return false;
      };

    size_t obstacle_columns = 0;
    for (const auto & entry : columns_) {
      const auto & col = entry.second;
      if (!isKeptColumn(col) || !hasEnoughNeighbors(entry.first)) {
        continue;
      }
      ++obstacle_columns;
      const double center = col.bearing_sum / col.count;
      const double half = std::atan2(0.65 * cfg.voxel_size, col.nearest);
      const int first = static_cast<int>(std::floor((center - half - angle_min) * inv_angle_inc));
      const int last = static_cast<int>(std::floor((center + half - angle_min) * inv_angle_inc));
      const int lo = std::max(0, std::min(first, col.first));
      const int hi = std::min(num_beams - 1, std::max(last, col.last));
      for (int b = lo; b <= hi; ++b) {
        float & cur = scan_msg.ranges[b];
        if (std::isnan(cur) || col.nearest < cur) {
          cur = static_cast<float>(col.nearest);
        }
      }
    }

    // [6/6] 保留有效命中，在空地票数足够或该射线仅见激光重合障碍时输出 +inf，确保视觉层旧低矮障碍能被及时清除。
    if (!voxel_mode_ && scan_pub_) {
      if (cfg.clear_free_space) {
        for (int b = 0; b < num_beams; ++b) {
          if (std::isnan(scan_msg.ranges[b]) &&
            (clear_votes_[b] >= cfg.min_ground_points_per_beam || lidar_suppressed_beam_[b]))
          {
            scan_msg.ranges[b] = kInf;
          }
        }
      }
      scan_pub_->publish(scan_msg);
    }

    if (need_cloud) {
      cloud_xyz_.clear();
      cloud_xyz_.reserve(voxels_.size() * 3);
      for (const auto & [key, acc] : voxels_) {
        const ColKey ckey{key.ix, key.iy};
        if (!isKeptColumn(columns_.at(ckey)) || !hasEnoughNeighbors(ckey)) {
          continue;
        }
        const double inv_n = 1.0 / acc.count;
        cloud_xyz_.push_back(static_cast<float>(acc.sum_x * inv_n));
        cloud_xyz_.push_back(static_cast<float>(acc.sum_y * inv_n));
        cloud_xyz_.push_back(static_cast<float>(acc.sum_z * inv_n));
      }
      publishPointCloud(cloud_pub_, msg->header.stamp, cfg.target_frame, cloud_xyz_);
    }

    // [6b/6] 稀疏 3D 清障射线端点云（位于光学坐标系 optical_frame，供 Nav2 VoxelLayer visual_clear 做三维射线清除）：
    //        仅在有订阅者时生成，过滤飞点与地下反光鬼影；使用 2D R2 准随机帧间相移消除静态时的 3D Bresenham
    //        体素漏扫空隙，对向上射线按 max_obstacle_height + 0.15 m 截断防被 ObservationBuffer 高度上限丢弃，
    //        并对有限命中回退 clear_endpoint_backoff_m 防削减静止障碍物前表面。
    if (cfg.clear_free_space && clear_cloud_pub_ && clear_cloud_pub_->get_subscription_count() > 0) {
      const uint32_t c_stride = static_cast<uint32_t>(std::max(1, cfg.clear_pixel_stride));
      const uint64_t c_phase = clear_phase_++;
      // 2D R2 低差异序列相移（phi_2 = 1.32471795724）：每帧保持同等稀疏点数，2~4 帧内均匀扫满整个 stride×stride 子网格
      const double r2_u = std::fmod(static_cast<double>(c_phase) * 0.7548776662466927, 1.0);
      const double r2_v = std::fmod(static_cast<double>(c_phase) * 0.5698402909980532, 1.0);
      const uint32_t u_off = (c_stride > 1) ?
        std::min(c_stride - 1, static_cast<uint32_t>(r2_u * static_cast<double>(c_stride))) : 0u;
      const uint32_t v_off = (c_stride > 1) ?
        std::min(c_stride - 1, static_cast<uint32_t>(r2_v * static_cast<double>(c_stride))) : 0u;
      const double z_clear_cap = cfg.max_obstacle_height + 0.15;

      clear_xyz_.clear();
      const size_t est_u = (u_end > u_start) ? (1 + (u_end - u_start - 1) / c_stride) : 0;
      const size_t est_v = (v_end > v_start) ? (1 + (v_end - v_start - 1) / c_stride) : 0;
      clear_xyz_.reserve(est_u * est_v * 3);

      for (uint32_t v = v_start + v_off; v < v_end; v += c_stride) {
        const uint8_t * row_ptr = data_ptr + static_cast<size_t>(v) * row_step;
        const double ny_opt = (static_cast<double>(v) - scy) * inv_fy;
        for (uint32_t u = u_start + u_off; u < u_end; u += c_stride) {
          double depth_m = 0.0;
          bool is_inf_ray = false;
          if (is_16u) {
            uint16_t raw = 0;
            std::memcpy(
              &raw, row_ptr + static_cast<size_t>(u) * sizeof(uint16_t), sizeof(uint16_t));
            if (raw == 0) {
              continue;
            }
            depth_m = static_cast<double>(raw) * cfg.depth_unit_scale;
          } else {
            float raw = 0.0f;
            std::memcpy(&raw, row_ptr + static_cast<size_t>(u) * sizeof(float), sizeof(float));
            if (!(raw > 0.0f)) {
              continue;
            }
            if (std::isinf(raw)) {
              is_inf_ray = true;
              depth_m = cfg.max_obstacle_distance;
            } else {
              depth_m = raw;
            }
          }

          if (!is_inf_ray) {
            if (depth_m < cfg.min_depth_raw) {
              continue;
            }
            if (cfg.max_depth_jump_m > 0.0 && u > 0 && u + 1 < msg->width &&
              v > 0 && v + 1 < msg->height)
            {
              const double tol = std::max(cfg.max_depth_jump_m, 0.05 * depth_m);
              auto checkNbr = [&](uint32_t nu, uint32_t nv) -> bool {
                  const uint8_t * nr = data_ptr + static_cast<size_t>(nv) * row_step;
                  double nd = 0.0;
                  if (is_16u) {
                    uint16_t nraw = 0;
                    std::memcpy(
                      &nraw, nr + static_cast<size_t>(nu) * sizeof(uint16_t), sizeof(uint16_t));
                    if (nraw == 0) {
                      return false;
                    }
                    nd = static_cast<double>(nraw) * cfg.depth_unit_scale;
                  } else {
                    float nraw = 0.0f;
                    std::memcpy(
                      &nraw, nr + static_cast<size_t>(nu) * sizeof(float), sizeof(float));
                    if (!(nraw > 0.0f) || std::isinf(nraw)) {
                      return false;
                    }
                    nd = nraw;
                  }
                  return std::abs(nd - depth_m) <= tol;
                };
              const int agree = (checkNbr(u - 1, v) ? 1 : 0) + (checkNbr(u + 1, v) ? 1 : 0) +
                (checkNbr(u, v - 1) ? 1 : 0) + (checkNbr(u, v + 1) ? 1 : 0);
              if (agree < 2) {
                continue;
              }
            }
          }

          const double nx_opt = (static_cast<double>(u) - scx) * inv_fx;
          const double dx_b = r00 * nx_opt + r01 * ny_opt + r02;
          const double dy_b = r10 * nx_opt + r11 * ny_opt + r12;
          const double dz_b = r20 * nx_opt + r21 * ny_opt + r22;
          const double bx = dx_b * depth_m + tx;
          const double by = dy_b * depth_m + ty;
          const double bz = dz_b * depth_m + tz;
          const double bh = gp_valid ? (gp_nx * bx + gp_ny * by + gp_nz * bz + gp_d) : bz;
          if (bh < cfg.min_ground_height) {
            continue;
          }
          // 跳过在最小检测距离前就已飞出障碍高度带的高空射线
          if (is_inf_ray && tz + dz_b * cfg.min_obstacle_distance > cfg.max_obstacle_height) {
            continue;
          }

          const double d_cap = is_inf_ray ?
            cfg.max_obstacle_distance :
            std::min(depth_m, cfg.max_depth_raw);
          double d_clear = is_inf_ray ? d_cap : (d_cap - cfg.clear_endpoint_backoff_m);
          // 对向上射线按 z_clear_cap（略高于 VoxelLayer 顶层）截断：既完整贯穿所有障碍体素层，
          // 又避免远处高墙/天花板端点高度超过 visual_clear.max_obstacle_height 被 ObservationBuffer 丢弃，同时缩短 3D raytrace 步数
          if (dz_b > 1e-4) {
            const double d_zcap = (z_clear_cap - tz) / dz_b;
            if (d_zcap > 0.0 && d_zcap < d_clear) {
              d_clear = d_zcap;
            }
          }
          if (d_clear < cfg.min_obstacle_distance) {
            continue;
          }
          clear_xyz_.push_back(static_cast<float>(nx_opt * d_clear));
          clear_xyz_.push_back(static_cast<float>(ny_opt * d_clear));
          clear_xyz_.push_back(static_cast<float>(d_clear));
        }
      }
      publishPointCloud(clear_cloud_pub_, msg->header.stamp, optical_frame, clear_xyz_);
    }

    if (cfg.publish_markers && marker_pub_->get_subscription_count() > 0) {
      publishRoiMarkers(
        msg->header.stamp, cfg, angle_min, angle_max, obstacle_columns,
        lidar_active, lidar_suppressed_columns, gp_valid, gp_valid ? (-gp_d / gp_nz) : 0.0);
    }
  }

  // 打包并发布 PointCloud2（通用 XYZ 打包逻辑，供障碍体素点云与稀疏清障点云共用）
  void publishPointCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub,
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id,
    const std::vector<float> & xyz)
  {
    const uint32_t num_points = static_cast<uint32_t>(xyz.size() / 3);
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = frame_id;
    cloud.height = 1;
    cloud.width = num_points;
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = 3 * sizeof(float);
    cloud.row_step = cloud.point_step * num_points;

    cloud.fields.resize(3);
    const char * names[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      cloud.fields[i].name = names[i];
      cloud.fields[i].offset = static_cast<uint32_t>(i * sizeof(float));
      cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      cloud.fields[i].count = 1;
    }

    cloud.data.resize(cloud.row_step);
    if (num_points > 0) {
      std::memcpy(cloud.data.data(), xyz.data(), cloud.row_step);
    }
    pub->publish(cloud);
  }

  // 发布 RViz 检测扇区边界线与参数状态文字 Marker（仅在有订阅者时生成）
  void publishRoiMarkers(
    const builtin_interfaces::msg::Time & stamp,
    const Params & cfg,
    double angle_min,
    double angle_max,
    size_t obstacle_columns,
    bool lidar_active,
    size_t lidar_suppressed_columns,
    bool ground_fit_valid,
    double ground_z0)
  {
    visualization_msgs::msg::MarkerArray arr;

    // 1. 绘制最小/最大障碍高度两层水平扇形检测边界框
    auto makeArc = [&](int id, double z_h, float r, float g, float b) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = cfg.scan_frame;
        m.ns = "visual_detection_roi";
        m.id = id;
        m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.scale.x = 0.02;
        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = 0.85f;

        const int steps = 24;
        auto pushPt = [&](double rad, double ang) {
            geometry_msgs::msg::Point pt;
            pt.x = rad * std::cos(ang);
            pt.y = std::clamp(rad * std::sin(ang), -cfg.max_lateral_distance, cfg.max_lateral_distance);
            pt.z = z_h;
            m.points.push_back(pt);
          };

        // 内弧（min_obstacle_distance）
        for (int i = 0; i <= steps; ++i) {
          const double a = angle_min + (angle_max - angle_min) * i / steps;
          pushPt(cfg.min_obstacle_distance, a);
        }
        // 外弧（max_obstacle_distance，反向遍历构成闭合扇形）
        for (int i = steps; i >= 0; --i) {
          const double a = angle_min + (angle_max - angle_min) * i / steps;
          pushPt(cfg.max_obstacle_distance, a);
        }
        pushPt(cfg.min_obstacle_distance, angle_min);
        return m;
      };

    arr.markers.push_back(makeArc(0, cfg.min_obstacle_height, 0.1f, 0.9f, 0.3f));
    arr.markers.push_back(makeArc(1, cfg.max_obstacle_height, 0.2f, 0.6f, 1.0f));

    // 2. 绘制检测范围与当前有效柱数量的状态文字标记
    visualization_msgs::msg::Marker text;
    text.header.stamp = stamp;
    text.header.frame_id = cfg.scan_frame;
    text.ns = "visual_detection_roi";
    text.id = 2;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = cfg.min_obstacle_distance + 0.3;
    text.pose.position.y = 0.0;
    text.pose.position.z = cfg.max_obstacle_height + 0.15;
    text.scale.z = 0.14;
    text.color.r = 1.0f;
    text.color.g = 1.0f;
    text.color.b = 0.2f;
    text.color.a = 0.95f;
    char buf[256];
    if (lidar_active && ground_fit_valid) {
      std::snprintf(
        buf, sizeof(buf),
        "Visual ROI: H=[%.2f,%.2f]m D=[%.2f,%.2f]m | Columns=%zu (LidarCut=%zu, Gnd=%+.1fcm)",
        cfg.min_obstacle_height, cfg.max_obstacle_height,
        cfg.min_obstacle_distance, cfg.max_obstacle_distance,
        obstacle_columns, lidar_suppressed_columns, ground_z0 * 100.0);
    } else if (lidar_active) {
      std::snprintf(
        buf, sizeof(buf),
        "Visual ROI: H=[%.2f,%.2f]m D=[%.2f,%.2f]m | Columns=%zu (LidarCut=%zu)",
        cfg.min_obstacle_height, cfg.max_obstacle_height,
        cfg.min_obstacle_distance, cfg.max_obstacle_distance,
        obstacle_columns, lidar_suppressed_columns);
    } else if (ground_fit_valid) {
      std::snprintf(
        buf, sizeof(buf),
        "Visual ROI: H=[%.2f,%.2f]m D=[%.2f,%.2f]m | Columns=%zu (Gnd=%+.1fcm)",
        cfg.min_obstacle_height, cfg.max_obstacle_height,
        cfg.min_obstacle_distance, cfg.max_obstacle_distance,
        obstacle_columns, ground_z0 * 100.0);
    } else {
      std::snprintf(
        buf, sizeof(buf),
        "Visual ROI: H=[%.2f,%.2f]m D=[%.2f,%.2f]m | Columns=%zu",
        cfg.min_obstacle_height, cfg.max_obstacle_height,
        cfg.min_obstacle_distance, cfg.max_obstacle_distance,
        obstacle_columns);
    }
    text.text = buf;
    arr.markers.push_back(text);

    marker_pub_->publish(arr);
  }

  Params params_;
  std::mutex param_mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  std::mutex info_mutex_;
  bool has_camera_info_{false};
  double fx_{0.0}, fy_{0.0}, cx_{0.0}, cy_{0.0};
  uint32_t info_width_{0}, info_height_{0};
  std::string info_frame_id_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  bool scan_tf_published_{false};
  std::string last_tf_target_frame_;
  std::string last_tf_scan_frame_;
  double last_cam_x_{0.0}, last_cam_y_{0.0}, last_cam_yaw_{0.0};
  uint64_t frame_counter_{0};

  std::mutex lidar_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_lidar_;
  rclcpp::Time lidar_recv_time_{0, 0, RCL_ROS_TIME};

  // 复用的单帧处理缓存（减少高频回调下的堆内存分配开销）
  std::vector<int> clear_votes_;
  std::vector<uint8_t> lidar_suppressed_beam_;
  std::vector<float> lidar_beam_min_;
  std::unordered_map<ColKey, std::vector<std::pair<double, double>>, ColKeyHash> lidar_grid_;
  std::vector<std::array<double, 3>> ground_cands_;
  bool has_ground_plane_{false};
  double gp_nx_{0.0}, gp_ny_{0.0}, gp_nz_{1.0}, gp_d_{0.0};
  std::array<double, 22> geometry_{};
  std::vector<Ray> rays_;
  std::unordered_map<VoxelKey, VoxelAccum, VoxelKeyHash> voxels_;
  std::unordered_map<ColKey, Column, ColKeyHash> columns_;
  bool voxel_mode_{true};
  uint64_t clear_phase_{0};
  std::vector<float> cloud_xyz_;
  std::vector<float> clear_xyz_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clear_cloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace nav2_visual_obstacle

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nav2_visual_obstacle::DepthObstacleNode>());
  rclcpp::shutdown();
  return 0;
}
