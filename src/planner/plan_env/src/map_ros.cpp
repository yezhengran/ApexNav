/**
 * @file map_ros.cpp
 * @brief Implementation of ROS2 interface for 2D SDF mapping system
 *
 * This file implements the MapROS class which provides the ROS2 interface for
 * the 2D signed distance field mapping system. It handles sensor data processing,
 * object detection integration, and real-time map visualization.
 *
 * @author Zager-Zhang
 */

#include <plan_env/map_ros.h>
#include <plan_env/camera_heading.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/crop_box.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>

#include <vector>
#include <chrono>
#include <functional>
#include <stdexcept>

using namespace std;
using namespace std::chrono_literals;

namespace apexnav_planner {

void MapROS::setMap(SDFMap2D* map)
{
  this->map_ = map;
}

void MapROS::setNode(rclcpp::Node::SharedPtr node)
{
  node_ = node;
}

void MapROS::init()
{
  if (!snapshot_target_)
    association_pub_ = node_->create_publisher<plan_env::msg::DetectionAssociation>(
        "/detector/associations", 10);
  // Load camera intrinsic parameters from ROS2 parameter server
  if (!node_->has_parameter("map_ros/fx")) {
    node_->declare_parameter("map_ros/fx", -1.0);
  }
  if (!node_->has_parameter("map_ros/fy")) {
    node_->declare_parameter("map_ros/fy", -1.0);
  }
  if (!node_->has_parameter("map_ros/cx")) {
    node_->declare_parameter("map_ros/cx", -1.0);
  }
  if (!node_->has_parameter("map_ros/cy")) {
    node_->declare_parameter("map_ros/cy", -1.0);
  }
  fx_ = node_->get_parameter("map_ros/fx").as_double();
  fy_ = node_->get_parameter("map_ros/fy").as_double();
  cx_ = node_->get_parameter("map_ros/cx").as_double();
  cy_ = node_->get_parameter("map_ros/cy").as_double();

  // Load depth filtering parameters
  if (!node_->has_parameter("map_ros/depth_filter_maxdist")) {
    node_->declare_parameter("map_ros/depth_filter_maxdist", -1.0);
  }
  if (!node_->has_parameter("map_ros/depth_filter_mindist")) {
    node_->declare_parameter("map_ros/depth_filter_mindist", -1.0);
  }
  if (!node_->has_parameter("map_ros/depth_filter_margin")) {
    node_->declare_parameter("map_ros/depth_filter_margin", -1);
  }
  if (!node_->has_parameter("map_ros/filter_min_height")) {
    node_->declare_parameter("map_ros/filter_min_height", 0.5);
  }
  if (!node_->has_parameter("map_ros/filter_max_height")) {
    node_->declare_parameter("map_ros/filter_max_height", 0.88);
  }
  if (!node_->has_parameter("map_ros/k_depth_scaling_factor")) {
    node_->declare_parameter("map_ros/k_depth_scaling_factor", -1.0);
  }
  if (!node_->has_parameter("map_ros/skip_pixel")) {
    node_->declare_parameter("map_ros/skip_pixel", -1);
  }
  if (!node_->has_parameter("map_ros/frame_id")) {
    node_->declare_parameter("map_ros/frame_id", "world");
  }
  if (!node_->has_parameter("map_ros/virtual_ground_height")) {
    node_->declare_parameter("map_ros/virtual_ground_height", -0.28);
  }

  depth_filter_maxdist_ = node_->get_parameter("map_ros/depth_filter_maxdist").as_double();
  depth_filter_mindist_ = node_->get_parameter("map_ros/depth_filter_mindist").as_double();
  depth_filter_margin_ = node_->get_parameter("map_ros/depth_filter_margin").as_int();
  filter_min_height_ = node_->get_parameter("map_ros/filter_min_height").as_double();
  filter_max_height_ = node_->get_parameter("map_ros/filter_max_height").as_double();
  k_depth_scaling_factor_ = node_->get_parameter("map_ros/k_depth_scaling_factor").as_double();
  skip_pixel_ = node_->get_parameter("map_ros/skip_pixel").as_int();
  frame_id_ = node_->get_parameter("map_ros/frame_id").as_string();
  virtual_ground_height_ = node_->get_parameter("map_ros/virtual_ground_height").as_double();

  // Handle Habitat simulator vs real-world configuration
  if (!node_->has_parameter("is_real_world")) {
    node_->declare_parameter("is_real_world", false);
  }
  bool is_real_world = node_->get_parameter("is_real_world").as_bool();
  if (!node_->has_parameter("map_ros/occupancy_source"))
    node_->declare_parameter("map_ros/occupancy_source", "depth");
  const auto source = node_->get_parameter("map_ros/occupancy_source").as_string();
  if (source != "depth" && source != "laser_front150" && source != "rgbd")
    throw std::invalid_argument("Unknown occupancy source");
  laser_occupancy_ = source == "laser_front150";
  rgbd_occupancy_ = source == "rgbd";
  if (!node_->has_parameter("map_ros/dynamic_depth"))
    node_->declare_parameter("map_ros/dynamic_depth", false);
  dynamic_depth_ = rgbd_occupancy_ && is_real_world && node_->get_parameter("map_ros/dynamic_depth").as_bool();
  if (!node_->has_parameter("map_ros/ground_free"))
    node_->declare_parameter("map_ros/ground_free", false);
  ground_free_ = node_->get_parameter("map_ros/ground_free").as_bool();
  if (!node_->has_parameter("map_ros/height_policy"))
    node_->declare_parameter("map_ros/height_policy", "legacy");
  const auto policy=node_->get_parameter("map_ros/height_policy").as_string();
  if (policy!="legacy" && policy!="floor20" && policy!="observed20" && policy!="binary20")
    throw std::invalid_argument("Unknown physical depth height policy");
  binary20_=policy=="binary20";
  observed20_=binary20_ || policy=="observed20";
  height20_=observed20_ || policy=="floor20";
  if (height20_ && (!dynamic_depth_ || !ground_free_ || filter_max_height_<=.20))
    throw std::invalid_argument("Height classification requires physical RGB-D ground processing");
  if (height20_) filter_min_height_=.20;
  if (!node_->has_parameter("map_ros/isolated_residuals"))
    node_->declare_parameter("map_ros/isolated_residuals",false);
  isolated_residuals_=node_->get_parameter("map_ros/isolated_residuals").as_bool();
  if (isolated_residuals_) {
    if (!binary20_) throw std::invalid_argument("Isolated residuals require physical binary20");
    map_->md_->suppressed_.resize(map_->mp_->buffer_size_,false);
  }
  if (!node_->has_parameter("map_ros/visited_radius_m"))
    node_->declare_parameter("map_ros/visited_radius_m", 0.);
  visited_radius_m_=node_->get_parameter("map_ros/visited_radius_m").as_double();
  if (!std::isfinite(visited_radius_m_) || visited_radius_m_<0. || visited_radius_m_>.30)
    throw std::invalid_argument("Invalid visited radius");
  if (!node_->has_parameter("map_ros/blind_zone_free"))
    node_->declare_parameter("map_ros/blind_zone_free",false);
  blind_zone_free_=node_->get_parameter("map_ros/blind_zone_free").as_bool();
  if (!node_->has_parameter("navigation.compact_body"))
    node_->declare_parameter("navigation.compact_body",false);
  compact_body_=node_->get_parameter("navigation.compact_body").as_bool();
  if (compact_body_ && (!binary20_ || !node_->has_parameter("navigation.body_planning") ||
      !node_->get_parameter("navigation.body_planning").as_bool()))
    throw std::invalid_argument("Compact body requires physical binary20 body planning");
  if (blind_zone_free_ && (visited_radius_m_<=0. || !binary20_ ||
      !node_->has_parameter("navigation.body_planning") ||
      !node_->get_parameter("navigation.body_planning").as_bool()))
    throw std::invalid_argument("Blind zone requires a physical binary20 session with body planning and visited cells");
  if (visited_radius_m_>0.) {
    if (!binary20_ || map_->mp_->min_occupancy_log_<=0.)
      throw std::invalid_argument("Visited cells require binary20 with an occupancy threshold above 0.5");
    for (int i=0;i<3;++i) {
      const auto key=std::string("map_ros/base_in_optical_")+"xyz"[i];
      if (!node_->has_parameter(key)) node_->declare_parameter(key, 0.);
      base_in_optical_[i]=node_->get_parameter(key).as_double();
    }
    if (!base_in_optical_.allFinite() || base_in_optical_.norm()<=.1 || base_in_optical_.norm()>2.)
      throw std::invalid_argument("Visited cells require the calibrated base origin in optical coordinates");
    map_->md_->visited_only_.resize(map_->mp_->buffer_size_,false);
  }
  if (!node_->has_parameter("map_ros/async_mapping"))
    node_->declare_parameter("map_ros/async_mapping", false);
  if (!node_->has_parameter("map_ros/horizontal_range_m"))
    node_->declare_parameter("map_ros/horizontal_range_m", 0.);
  async_mapping_=node_->get_parameter("map_ros/async_mapping").as_bool();
  horizontal_range_m_=node_->get_parameter("map_ros/horizontal_range_m").as_double();
  if (!std::isfinite(horizontal_range_m_) || (horizontal_range_m_!=0. &&
      (!observed20_ || horizontal_range_m_<1. || horizontal_range_m_>depth_filter_maxdist_)))
    throw std::invalid_argument("Horizontal range requires observed20 or binary20 and a valid metric distance");
  if (!node_->has_parameter("map_ros/independent_target_range"))
    node_->declare_parameter("map_ros/independent_target_range", false);
  independent_target_range_=node_->get_parameter("map_ros/independent_target_range").as_bool();
  if (independent_target_range_ && (!observed20_ || horizontal_range_m_==0.))
    throw std::invalid_argument("Independent target range requires a range-limited physical RGB-D grid");
  if (!node_->has_parameter("map_ros/flat_room"))
    node_->declare_parameter("map_ros/flat_room", false);
  flat_room_=node_->get_parameter("map_ros/flat_room").as_bool();
  if (visited_radius_m_>.25 && !(flat_room_ && blind_zone_free_))
    throw std::invalid_argument("Extended base coverage requires flat-room blind-zone handling");
  if (flat_room_ && !binary20_)
    throw std::invalid_argument("Flat room requires physical RGB-D binary20");
  if (async_mapping_ && (!observed20_ || !node_->has_parameter("navigation.turn_replan") ||
                         !node_->get_parameter("navigation.turn_replan").as_bool()))
    throw std::invalid_argument("Asynchronous mapping requires a physical observed20 or binary20 grid");
  if (!node_->has_parameter("navigation.soft_inflation"))
    node_->declare_parameter("navigation.soft_inflation", false);
  soft_inflation_=node_->get_parameter("navigation.soft_inflation").as_bool();
  if (!node_->has_parameter("navigation.strict_inflation"))
    node_->declare_parameter("navigation.strict_inflation", false);
  strict_inflation_=node_->get_parameter("navigation.strict_inflation").as_bool();
  if (strict_inflation_ && (soft_inflation_ || !compact_body_ ||
      !node_->has_parameter("navigation.turn_replan") || !node_->get_parameter("navigation.turn_replan").as_bool() ||
      std::abs(map_->mp_->obstacles_inflation_-.45)>1e-9 || std::abs(map_->mp_->resolution_-.05)>1e-9))
    throw std::invalid_argument("Strict RGB-D planning requires compact body, turn replanning and a 45 cm exclusion on a 5 cm grid");
  if (soft_inflation_ && (!height20_ || !node_->has_parameter("navigation.turn_replan") ||
                          !node_->get_parameter("navigation.turn_replan").as_bool()))
    throw std::invalid_argument("Soft inflation requires physical height-filtered RGB-D and turn replanning");
  measured_approach_ = node_->has_parameter("navigation.measured_approach") &&
      node_->get_parameter("navigation.measured_approach").as_bool();
  if ((ground_free_ || measured_approach_) && !dynamic_depth_)
    throw std::invalid_argument("Ground support and measured approach require physical dynamic RGB-D");
  if (streamsOccupancy() && !is_real_world)
    throw std::invalid_argument("Streaming occupancy is a physical-only profile");
  if (rgbd_occupancy_ && (skip_pixel_ < 1 || depth_filter_margin_ < 0 ||
      !std::isfinite(cx_) || !std::isfinite(cy_) || !std::isfinite(fx_) || !std::isfinite(fy_) ||
      fx_ <= 0 || fy_ <= 0))
    throw std::invalid_argument("Invalid RGB-D projection parameters");
  if (!node_->has_parameter("map_ros/publish_occupancy_grid"))
    node_->declare_parameter("map_ros/publish_occupancy_grid", false);
  if (async_mapping_ && !node_->get_parameter("map_ros/publish_occupancy_grid").as_bool())
    throw std::invalid_argument("Asynchronous mapping requires occupancy and clearance publishers");
  if (!snapshot_target_ && streamsOccupancy() && node_->get_parameter("map_ros/publish_occupancy_grid").as_bool()) {
    // Optional, read-only export. Baseline simulation and mapping updates are unchanged.
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    grid_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/grid_map/occupancy_grid", qos);
    inflated_grid_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/grid_map/inflated_grid", qos);
    if (height20_)
      clearance_pub_=node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "/grid_map/rgbd_clearance",qos);
    const bool live_grid = rgbd_occupancy_ && node_->has_parameter("navigation.turn_replan") &&
        node_->get_parameter("navigation.turn_replan").as_bool();
    if (!async_mapping_)
      grid_timer_ = node_->create_wall_timer(live_grid ? 50ms : 1000ms,
          std::bind(&MapROS::publishOccupancyGrids, this));
  }
  if (laser_occupancy_) {
    laser_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::LaserScan>>(
        node_, "/real_world/front_scan", rmw_qos_profile_default);
    laser_pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
        node_, "/real_world/laser_pose", rmw_qos_profile_default);
    sync_laser_pose_ = std::make_shared<message_filters::Synchronizer<SyncPolicyLaserPose>>(
        SyncPolicyLaserPose(10), *laser_sub_, *laser_pose_sub_);
    sync_laser_pose_->registerCallback(std::bind(&MapROS::laserPoseCallback, this,
        std::placeholders::_1, std::placeholders::_2));
  }

  if (!is_real_world) {
    // Override depth parameters with Habitat simulator settings
    if (!node_->has_parameter("habitat.simulator.agents.main_agent.sim_sensors.depth_sensor.max_depth")) {
      node_->declare_parameter("habitat.simulator.agents.main_agent.sim_sensors.depth_sensor.max_depth", -1.0);
    }
    if (!node_->has_parameter("habitat.simulator.agents.main_agent.sim_sensors.depth_sensor.min_depth")) {
      node_->declare_parameter("habitat.simulator.agents.main_agent.sim_sensors.depth_sensor.min_depth", -1.0);
    }
    double habitat_max_depth = node_->get_parameter("habitat.simulator.agents.main_agent.sim_sensors.depth_sensor.max_depth").as_double();
    double habitat_min_depth = node_->get_parameter("habitat.simulator.agents.main_agent.sim_sensors.depth_sensor.min_depth").as_double();
    if (habitat_max_depth != -1.0 && habitat_min_depth != -1.0) {
      depth_filter_maxdist_ = habitat_max_depth;
      depth_filter_mindist_ = habitat_min_depth;
      RCLCPP_WARN(node_->get_logger(),
          "Using habitat simulator params, set depth_filter_range = [%.2f, %.2f] m",
          habitat_min_depth, habitat_max_depth);
    }
  }

  // Initialize point cloud data structures
  depth_cloud_.reset(new PointCloud3D());
  filtered_depth_cloud2d_.reset(new PointCloud2D());

  // Pre-allocate point cloud vectors for efficiency
  proj_points_.resize(640 * 480 / (skip_pixel_ * skip_pixel_));
  depth_cloud_->points.resize(640 * 480 / (skip_pixel_ * skip_pixel_));
  proj_points_cnt_ = 0;
  depth_image_.reset(new cv::Mat);

  // Initialize state flags
  local_updated_ = false;
  esdf_need_update_ = false;

  if (snapshot_target_) {
    grid_pub_ = snapshot_target_->grid_pub_;
    inflated_grid_pub_ = snapshot_target_->inflated_grid_pub_;
    clearance_pub_ = snapshot_target_->clearance_pub_;
    depth_cloud_pub_ = snapshot_target_->depth_cloud_pub_;
    filtered_depth_cloud_pub_ = snapshot_target_->filtered_depth_cloud_pub_;
    mapping_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    subscribeRgbd();
    return;
  }

  // Setup periodic timers for map updates and visualization
  esdf_timer_ = node_->create_wall_timer(100ms, std::bind(&MapROS::updateESDFCallback, this));
  vis_timer_ = node_->create_wall_timer(250ms, std::bind(&MapROS::visCallback, this));

  // Setup publishers for map visualization
  occupied_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/occupied", 10);
  unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/unknown", 10);
  free_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/free", 10);
  occupied_inflate_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/occupied_inflate", 10);

  object_grid_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/occupancy_object", 10);
  esdf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/esdf", 10);
  update_range_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "/grid_map/update_range", 10);
  depth_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/depth_cloud", 10);
  filtered_depth_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/filtered_depth_cloud", 10);
  filtered_object_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/filtered_object_cloud", 10);
  all_object_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/all_object_cloud", 10);
  over_depth_object_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/over_depth_object_cloud", 10);
  value_map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/value_map", 10);
  confidence_map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/grid_map/confidence_map", 10);

  // Setup subscribers for object detection and ITM scores
  // The optional simulator transaction owns these updates. Legacy sensor
  // subscriptions remain exactly as before when navigation.step_sync is off.
  const bool step_sync = node_->has_parameter("navigation.step_sync") &&
      node_->get_parameter("navigation.step_sync").as_bool();
  if (rgbd_occupancy_) {
    if (!step_sync)
      throw std::invalid_argument("RGB-D streaming needs the physical observation service");
    if (!async_mapping_) subscribeRgbd();
  }
  if (!step_sync) {
    detected_object_cloud_sub_ = node_->create_subscription<plan_env::msg::MultipleMasksWithConfidence>(
        "/detector/clouds_with_scores", 10,
        std::bind(&MapROS::detectedObjectCloudCallback, this, std::placeholders::_1));
    itm_score_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
        "/blip2/cosine_score", 10,
        std::bind(&MapROS::itmScoreCallback, this, std::placeholders::_1));

    // Setup synchronized subscribers for depth image and pose data
    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        node_, "/map_ros/depth", qos_profile);
    pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
        node_, "/map_ros/pose", qos_profile);

    sync_image_pose_ = std::make_shared<message_filters::Synchronizer<SyncPolicyImagePose>>(
        SyncPolicyImagePose(20), *depth_sub_, *pose_sub_);
    sync_image_pose_->registerCallback(
        std::bind(&MapROS::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

  // Initialize object tracking variables
  continue_over_depth_count_ = -1;
  itm_score_ = -1.0;
  map_start_time_ = node_->get_clock()->now();
}

void MapROS::subscribeRgbd()
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = mapping_group_;
  auto qos = rmw_qos_profile_default;
  if (async_mapping_) qos.depth = 3;
  depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
      node_, "/map_ros/depth", qos, options);
  pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
      node_, "/map_ros/pose", qos, options);
  sync_rgbd_pose_ = std::make_shared<message_filters::Synchronizer<SyncPolicyRgbdPose>>(
      SyncPolicyRgbdPose(5), *depth_sub_, *pose_sub_);
  sync_rgbd_pose_->registerCallback(std::bind(&MapROS::rgbdPoseCallback, this,
      std::placeholders::_1, std::placeholders::_2));
}

void MapROS::queueSnapshot(int64_t stamp)
{
  // Never hold the inbox lock while copying, planning or publishing. Depth
  // frames can replace the pending map, but not the map used by a running plan.
  Snapshot snapshot{std::make_unique<MapData2D>(*map_->md_), ground_.uncertain, stamp};
  auto& target = *snapshot_target_;
  std::lock_guard<std::mutex> lock(target.inbox_mutex_);
  if (target.pending_.grid) {
    auto& prev=*target.pending_.grid;
    auto& next=*snapshot.grid;
    next.local_update_mind_=prev.local_update_mind_.cwiseMin(next.local_update_mind_);
    next.local_update_maxd_=prev.local_update_maxd_.cwiseMax(next.local_update_maxd_);
  }
  std::swap(target.pending_,snapshot);
  target.pending_free_.merge(rgbd_free_grids_);
  while (target.pending_free_.size()>320) target.pending_free_.erase(target.pending_free_.begin());
}

void MapROS::consumeSnapshot()
{
  if (!mapping_worker_) return;
  Snapshot next;
  {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    if (!pending_.grid) return;
    std::swap(next,pending_);
    rgbd_free_grids_.merge(pending_free_);
  }
  while (rgbd_free_grids_.size()>320) rgbd_free_grids_.erase(rgbd_free_grids_.begin());
  map_->md_.swap(next.grid);
  ground_.uncertain.swap(next.uncertainty);
  last_map_stamp_ns_=next.stamp;
}

bool MapROS::withinRange(double x, double y) const
{
  if (horizontal_range_m_==0.) return true;
  const double dx=x-camera_pos_.x(), dy=y-camera_pos_.y();
  return dx*dx+dy*dy<=horizontal_range_m_*horizontal_range_m_+1e-12;
}

void MapROS::visCallback()
{
  // Publish all visualization topics
  publishOccupied();
  publishInfOccupied();
  publishObjectMap();
  publishUnknown();
  publishFree();
  publishValueMap();
  // publishConfidenceMap();
  publishESDFMap();
  // publishUpdateRange();
}

void MapROS::publishOccupancyGrids()
{
  if (!grid_pub_ || last_map_stamp_ns_ <= last_grid_stamp_ns_)
    return;
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = frame_id_;
  // Preserve the source measurement time even if the mapper has stopped.
  grid.header.stamp = rclcpp::Time(last_map_stamp_ns_);
  grid.info.map_load_time = map_start_time_;
  grid.info.resolution = map_->mp_->resolution_;
  grid.info.width = map_->mp_->map_voxel_num_.x();
  grid.info.height = map_->mp_->map_voxel_num_.y();
  grid.info.origin.position.x = map_->mp_->map_origin_.x();
  grid.info.origin.position.y = map_->mp_->map_origin_.y();
  grid.info.origin.orientation.w = 1.0;
  grid.data.resize(static_cast<size_t>(grid.info.width) * grid.info.height);
  auto inflated = grid;
  // Internal SDF storage is x-major; ROS is row-major, x changes first.
  for (unsigned y = 0; y < grid.info.height; ++y)
    for (unsigned x = 0; x < grid.info.width; ++x) {
      const Eigen::Vector2i index(x, y);
      const auto offset = static_cast<size_t>(y) * grid.info.width + x;
      const int value = map_->getOccupancy(index);
      grid.data[offset] = value == SDFMap2D::UNKNOWN || value < 0 ? -1 :
          (value == SDFMap2D::OCCUPIED ? 100 : 0);
      inflated.data[offset] = map_->getInflateOccupancy(index) == 1 ? 100 : grid.data[offset];
    }
  grid_pub_->publish(grid);
  inflated_grid_pub_->publish(inflated);
  if (clearance_pub_) {
    // All height policies preserve the same clearance veto for a measured low
    // surface, regardless of the public map's free/unknown classification.
    for (size_t i=0;i<ground_.uncertain.size();++i) {
      const bool inferred=visited_radius_m_>0. && map_->md_->visited_only_[i];
      const bool suppressed=isolated_residuals_ && map_->md_->suppressed_[i];
      if (!ground_.uncertain[i] && !inferred && !suppressed) continue;
      const auto cell=map_->addressToIdx(i);
      auto& value=grid.data[cell.y()*grid.info.width+cell.x()];
      // Keep inferred cells distinct from measured floor. The local guard
      // has its own body geometry and the operator-verified start region.
      if (suppressed) value=100;
      else if (value!=100) value=ground_.uncertain[i] ? 50 : -1;
    }
    clearance_pub_->publish(grid);
  }
  last_grid_stamp_ns_ = last_map_stamp_ns_;
}

void MapROS::itmScoreCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  itm_score_ = msg->data;
}

void MapROS::detectedObjectCloudCallback(const plan_env::msg::MultipleMasksWithConfidence::SharedPtr msg)
{
  plan_env::msg::DetectionAssociation association;
  association.episode_token = msg->episode_token;
  association.observation_id = msg->observation_id;
  association.candidate_ids.assign(msg->point_clouds.size(), 0);
  association.reasons.assign(msg->point_clouds.size(), "filtered");
  association.bounds.assign(4 * msg->point_clouds.size(), 0.0);
  auto publish_association = [&]() {
    if (msg->episode_token) association_pub_->publish(association);
  };
  // Validate message structure consistency
  if (!(msg->confidence_scores.size() == msg->point_clouds.size() &&
          msg->confidence_scores.size() == msg->label_indices.size())) {
    RCLCPP_ERROR(node_->get_logger(), "[Bug] The MultipleMasksWithConfidence msg is wrong!!!");
    std::fill(association.reasons.begin(), association.reasons.end(), "invalid_arrays");
    publish_association();
    return;
  }

  if (msg->episode_token) {
    auto& token = map_->object_map2d_->evidence_episode_token_;
    // Tokens are monotonic wall-clock nanoseconds, assigned once per reset.
    // A stale message must never acquire a current episode's candidate ID.
    if ((token && token != msg->episode_token) ||
        rclcpp::Time(msg->header.stamp) < map_start_time_) {
      std::fill(association.reasons.begin(), association.reasons.end(), "stale_episode");
      publish_association();
      return;
    }
    token = msg->episode_token;
  }

  auto t1 = node_->get_clock()->now();

  // Check camera orientation - only process when looking down (for better object detection)
  Eigen::Vector3d euler =
      camera_q_.toRotationMatrix().eulerAngles(2, 1, 0);  // ZYX order: yaw, roll, pitch
  if (euler[2] < 0)
    euler[2] += M_PI;
  double camera_pitch = euler[2];
  const bool physical = node_->has_parameter("is_real_world") &&
      node_->get_parameter("is_real_world").as_bool();
  // The legacy roll-based gate describes Habitat's camera axes. Physical
  // optical TF already projects measured points into world coordinates.
  if (!physical && camera_pitch < 1.5) {
    std::fill(association.reasons.begin(), association.reasons.end(), "camera_orientation");
    publish_association();
    return;
  }

  // Backup previous over-depth object cloud for consistency tracking
  auto last_over_depth_cloud =
      std::make_shared<PointCloud3D>(*map_->object_map2d_->over_depth_object_cloud_);
  map_->object_map2d_->over_depth_object_cloud_.reset(new PointCloud3D());

  // Initialize point cloud processing tools and containers
  pcl::VoxelGrid<Point3D> voxel_filter;
  PointCloud3D::Ptr all_object_cloud(new PointCloud3D());
  PointCloud3D::Ptr filtered_all_object_cloud(new PointCloud3D());
  vector<DetectedObject> detected_objects;

  // Process each detected object in the message
  for (size_t i = 0; i < msg->confidence_scores.size(); i++) {
    auto cloud = msg->point_clouds[i];
    auto confidence_score = msg->confidence_scores[i];
    auto label = msg->label_indices[i];

    // Convert ROS2 message to PCL point cloud
    PointCloud3D::Ptr single_object_cloud(new PointCloud3D());
    pcl::fromROSMsg(cloud, *single_object_cloud);
    *all_object_cloud += *single_object_cloud;

    // Apply voxel grid downsampling to reduce computational load
    voxel_filter.setInputCloud(single_object_cloud);
    voxel_filter.setLeafSize(0.04f, 0.04f, 0.06f);
    voxel_filter.filter(*single_object_cloud);

    // Filter out points beyond sensor accuracy range (>5m depth is unreliable)
    PointCloud3D::Ptr tmp_object_cloud(new PointCloud3D());
    PointCloud3D::Ptr over_depth_object_cloud(new PointCloud3D());
    for (auto object_pt : single_object_cloud->points) {
      // The requested class can be seen beyond the occupancy boundary.
      // Keep the reliable sensor range and clustering checks below.
      if (!(independent_target_range_ && label==0) && !withinRange(object_pt.x,object_pt.y)) continue;
      Eigen::Vector3d object_pt3d = Eigen::Vector3d(object_pt.x, object_pt.y, object_pt.z);
      if ((object_pt3d - camera_pos_).norm() > depth_filter_maxdist_ - 0.10) {
        // Store over-depth points for target objects (label == 0) for tracking consistency
        if (label == 0)
          over_depth_object_cloud->points.push_back(object_pt);
        continue;
      }
      tmp_object_cloud->points.push_back(object_pt);
    }
    single_object_cloud = tmp_object_cloud;

    // Skip objects that are entirely beyond valid depth range
    if (single_object_cloud->points.empty()) {
      association.reasons[i] = "no_in_range_points";
      if (!over_depth_object_cloud->points.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "Have all over depth object cloud!!!!");
        *map_->object_map2d_->over_depth_object_cloud_ += *over_depth_object_cloud;
      }
      continue;
    }

    // Apply DBSCAN clustering to remove noise and outliers
    single_object_cloud = dbscan(single_object_cloud, 0.12f, 10);
    if (single_object_cloud == nullptr) {
      association.reasons[i] = "dbscan";
      RCLCPP_ERROR(node_->get_logger(), "After DBSCAN, no point cloud cluster!!");
      continue;
    }

    if (single_object_cloud->points.empty()) {
      association.reasons[i] = "empty_filtered_cloud";
      RCLCPP_ERROR(node_->get_logger(), "Single object point cloud is empty!!!");
      continue;
    }

    // Accumulate filtered object data
    *filtered_all_object_cloud += *single_object_cloud;
    DetectedObject detected_object;
    detected_object.cloud = single_object_cloud;
    detected_object.score = confidence_score;
    detected_object.label = label;
    detected_object.source_index = static_cast<int>(i);
    association.reasons[i] = "no_occupied_cluster";
    detected_objects.push_back(detected_object);
  }

  // Maintain consistency in over-depth object tracking
  if (continue_over_depth_count_ == -1 &&
      !map_->object_map2d_->over_depth_object_cloud_->points.empty())
    continue_over_depth_count_ = 0;
  else if (continue_over_depth_count_ <= 4 && continue_over_depth_count_ >= 0) {
    continue_over_depth_count_++;
    *map_->object_map2d_->over_depth_object_cloud_ = *last_over_depth_cloud;
  }
  else {
    continue_over_depth_count_ = -1;
  }

  // Publish visualization point clouds for debugging and monitoring
  publishPointCloud(filtered_object_cloud_pub_, filtered_all_object_cloud);
  publishPointCloud(all_object_cloud_pub_, all_object_cloud);
  publishPointCloud(over_depth_object_cloud_pub_, map_->object_map2d_->over_depth_object_cloud_);

  // Update object map with processed detection results
  *map_->object_map2d_->all_object_clouds_ = *filtered_all_object_cloud;
  vector<int> detected_object_cluster_ids;
  vector<int> source_cluster_ids(msg->point_clouds.size(), -1);
  map_->inputObjectCloud2D(detected_objects, detected_object_cluster_ids,
                         msg->episode_token ? &source_cluster_ids : nullptr);
  if (msg->episode_token) {
    for (size_t i = 0; i < source_cluster_ids.size(); ++i) {
      if (measured_approach_ && source_cluster_ids[i]>=0 && msg->label_indices[i]==0 &&
          msg->header.frame_id=="world") {
        PointCloud3D samples;
        pcl::fromROSMsg(msg->point_clouds[i], samples);
        if (horizontal_range_m_>0. && !independent_target_range_) {
          auto& pts=samples.points;
          pts.erase(std::remove_if(pts.begin(),pts.end(),
              [this](const Point3D& p){return !withinRange(p.x,p.y);}),pts.end());
        }
        targets_[source_cluster_ids[i]].observe(samples.points,
            rclcpp::Time(msg->header.stamp).nanoseconds());
      }
      vector<double> info;
      if (map_->object_map2d_->reviewInfo(source_cluster_ids[i], info)) {
        association.candidate_ids[i] = source_cluster_ids[i] + 1;
        association.reasons[i] = "assigned";
        std::copy(info.begin() + 6, info.end(), association.bounds.begin() + 4 * i);
      }
    }
    publish_association();
  }

  // Extract observation data from depth sensor for objects not detected by vision
  getObservationObjectsCloud(detected_object_cluster_ids);

  double object_map_process_time = (node_->get_clock()->now() - t1).seconds();
  RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
      "[Calculating Time] Object Map process time = %.3f s", object_map_process_time);
}

bool MapROS::observationReady() const
{
  if (streamsOccupancy()) {
    const auto age = node_->get_clock()->now().nanoseconds() - last_map_stamp_ns_;
    if (!last_map_stamp_ns_ || age < 0 || age > 500000000) return false;
  }
  return true;
}

bool MapROS::applyObservation(const plan_env::msg::NavigationObservation& observation)
{
  if (!observationReady()) return false;
  // Called on the node's mutually exclusive default callback group. Complete
  // all map inputs (including ESDF) before replying to the simulator barrier.
  itm_score_ = observation.itm_score;
  depthPoseCallback(std::make_shared<sensor_msgs::msg::Image>(observation.depth),
      std::make_shared<nav_msgs::msg::Odometry>(observation.camera_pose));
  const bool physical_shared = node_->has_parameter("navigation.shared_review") &&
      node_->get_parameter("navigation.shared_review").as_bool();
  // The physical runner detects while stationary, including its initial
  // frame. Preserve simulation's historical map-only initial observation.
  if (observation.observation_id > 0 || physical_shared)
    detectedObjectCloudCallback(
        std::make_shared<plan_env::msg::MultipleMasksWithConfidence>(observation.detections));
  updateESDFCallback();
  return true;
}

void MapROS::laserPoseCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan,
    const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
{
  if (!laser_occupancy_) return;
  const int64_t stamp = rclcpp::Time(scan->header.stamp).nanoseconds();
  const auto age = node_->get_clock()->now().nanoseconds()-stamp;
  const auto& p = pose->pose.pose.position;
  const auto& q = pose->pose.pose.orientation;
  if (scan->header.frame_id != "laser_front" || pose->header.frame_id != "world" ||
      pose->child_frame_id != "laser_front" || scan->header.stamp != pose->header.stamp ||
      stamp <= last_map_stamp_ns_ || age < 0 || age > 250000000 || scan->ranges.size() != 682 ||
      !std::isfinite(scan->angle_min) || !std::isfinite(scan->angle_increment) ||
      std::abs(scan->angle_increment-2*M_PI/1024) > 1e-6 ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.z) || !std::isfinite(q.w) || q.x != 0 || q.y != 0 ||
      std::abs(q.z*q.z+q.w*q.w-1) > 1e-4) return;
  Eigen::Vector3d origin(p.x,p.y,p.z);
  if (!map_->isInMap(Eigen::Vector2d(p.x,p.y))) return;
  const double yaw = 2*std::atan2(q.z,q.w);
  PointCloud2D::Ptr endpoints(new PointCloud2D());
  for (size_t i=0; i<scan->ranges.size(); ++i) {
    const double a = scan->angle_min+i*scan->angle_increment;
    const double bearing = std::atan2(std::sin(a),std::cos(a));
    const double r = scan->ranges[i];
    // Invalid/out-of-sector beams produce neither occupied nor free cells.
    if (!std::isfinite(r) || r < .02 || r > 5.6 || std::abs(bearing) > 75*M_PI/180+1e-6) continue;
    Point2D pt; pt.x=p.x+r*std::cos(yaw+a); pt.y=p.y+r*std::sin(yaw+a);
    endpoints->push_back(pt);
  }
  if (endpoints->size() < 40) return;
  map_->inputDepthCloud2D(endpoints,origin,laser_free_grids_);
  if (local_updated_) {
    map_->clearAndInflateLocalMap(); esdf_need_update_=true; local_updated_=false;
  }
  updateESDFCallback();
  last_map_stamp_ns_=stamp;
}

void MapROS::updateESDFCallback()
{
  if (!esdf_need_update_)
    return;

  auto t1 = node_->get_clock()->now();
  map_->updateESDFMap();
  esdf_need_update_ = false;
  double esdf_time = (node_->get_clock()->now() - t1).seconds();
  RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 50000,
      "[Calculating Time] ESDF Map process time = %.3f s", esdf_time);
}

void MapROS::rgbdPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img,
    const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
{
  const auto stamp = rclcpp::Time(img->header.stamp).nanoseconds();
  const auto age = node_->get_clock()->now().nanoseconds() - stamp;
  const auto& p = pose->pose.pose.position;
  const auto& q = pose->pose.pose.orientation;
  const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (img->header.frame_id != "camera_color_optical_frame" || pose->header.frame_id != "world" ||
      pose->child_frame_id != img->header.frame_id || img->header.stamp != pose->header.stamp ||
      stamp <= last_map_stamp_ns_ || age < 0 || age > 500000000 ||
      img->encoding != "16UC1" || img->width > 1920 || img->height > 1080 ||
      img->width <= 2ULL*depth_filter_margin_ || img->height <= 2ULL*depth_filter_margin_ ||
      img->step != img->width*2 || img->data.size() != img->step*img->height ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(norm2) || std::abs(norm2-1) > 1e-4) return;
  if (!projectDepth(img, pose) || !proj_points_cnt_) {
    for (auto& entry : depth_evidence_) entry.second.clear_count = 0;
    if (ground_free_) {
      ground_.visible.clear();
      ground_.observed_unknown.clear();
    }
    return;
  }
  if (ground_free_) {
    const auto& mp = *map_->mp_;
    ground_.update(depth_cloud_->points, mp.map_origin_, mp.resolution_,
                   mp.map_voxel_num_.x(), mp.map_voxel_num_.y(), filter_max_height_, height20_,
                   observed20_, binary20_, isolated_residuals_, flat_room_);
  }
  filterPointCloudToXY(stamp);
  if (filtered_depth_cloud2d_->empty() && cleared_cells_.empty() && ground_.visible.empty()
      && ground_.observed_unknown.empty()) return;
  map_->inputDepthCloud2D(filtered_depth_cloud2d_, camera_pos_, rgbd_free_grids_[stamp]);
  // Cover the 30 s inference deadline at the camera bridge's 10 Hz maximum.
  while (rgbd_free_grids_.size() > 320) rgbd_free_grids_.erase(rgbd_free_grids_.begin());
  if (local_updated_) {
    map_->clearAndInflateLocalMap();
    esdf_need_update_ = true;
    local_updated_ = false;
  }
  updateESDFCallback();
  last_map_stamp_ns_ = stamp;
  if (snapshot_target_) {
    // The live collision map must not wait for the next planning tick.
    publishOccupancyGrids();
    queueSnapshot(stamp);
  }
}

bool MapROS::projectDepth(
    const sensor_msgs::msg::Image::ConstSharedPtr& img,
    const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
{
  // Extract camera pose from odometry message
  camera_pos_(0) = pose->pose.pose.position.x;
  camera_pos_(1) = pose->pose.pose.position.y;
  camera_pos_(2) = pose->pose.pose.position.z;
  camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
      pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);

  Eigen::Vector2d camera_pos = camera_pos_.head<2>();
  // Skip processing if camera is outside map bounds
  if (!map_->isInMap(camera_pos))
    return false;

  // Convert depth image format (Habitat publishes Float32, some sensors use 8UC1)
  cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, k_depth_scaling_factor_);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_8UC1)
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, 255.0);
  cv_ptr->image.copyTo(*depth_image_);

  processDepthImage();
  return true;
}

void MapROS::depthPoseCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr& img,
    const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
{
  auto t1 = node_->get_clock()->now();
  if (!projectDepth(img, pose)) return;
  // Calculate camera yaw angle for value map updates
  const bool physical = node_->has_parameter("is_real_world") &&
      node_->get_parameter("is_real_world").as_bool();
  const double camera_yaw = cameraMapHeading(camera_q_.toRotationMatrix(), physical);
  Eigen::Vector2d camera_pos = Eigen::Vector2d(camera_pos_(0), camera_pos_(1));

  // The streaming mapper has already integrated the exposure, possibly
  // seconds before detection finished. Never vote twice or rewind the map.
  vector<Eigen::Vector2i> free_grids;
  if (rgbd_occupancy_) {
    const auto it = rgbd_free_grids_.find(rclcpp::Time(img->header.stamp).nanoseconds());
    if (it != rgbd_free_grids_.end()) free_grids = it->second;
  } else if (laser_occupancy_) {
    free_grids = laser_free_grids_;
  } else {
    filterPointCloudToXY();
    dilateGrids(free_grids, 1);
    map_->inputDepthCloud2D(filtered_depth_cloud2d_, camera_pos_, free_grids);
  }
  double process_time = (node_->get_clock()->now() - t1).seconds();
  RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 50000,
      "[Calculating Time] Grid Map process time = %.3f s", process_time);

  t1 = node_->get_clock()->now();
  // Update semantic value map if ITM score is available
  if (itm_score_ != -1.0)
    map_->value_map_->updateValueMap(camera_pos, camera_yaw, free_grids, itm_score_);
  double value_map_time = (node_->get_clock()->now() - t1).seconds();
  RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 50000,
      "[Calculating Time] Value Map process time = %.3f s", value_map_time);

  // Trigger ESDF update if local map has been updated
  if (local_updated_) {
    map_->clearAndInflateLocalMap();
    esdf_need_update_ = true;
    local_updated_ = false;
  }
}

void MapROS::processDepthImage()
{
  proj_points_cnt_ = 0;

  uint16_t* row_ptr;
  int cols = depth_image_->cols;
  int rows = depth_image_->rows;
  double depth;
  Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();
  Eigen::Vector3d pt_cur, pt_world;
  const double inv_factor = 1.0 / k_depth_scaling_factor_;
  const bool real_world = node_->has_parameter("is_real_world") &&
      node_->get_parameter("is_real_world").as_bool();
  if (real_world) depth_cloud_->resize(static_cast<size_t>(rows) * cols);

  // Iterate through depth image pixels with margin and skipping for efficiency
  for (int v = depth_filter_margin_; v < rows - depth_filter_margin_; v += skip_pixel_) {
    row_ptr = depth_image_->ptr<uint16_t>(v) + depth_filter_margin_;
    for (int u = depth_filter_margin_; u < cols - depth_filter_margin_; u += skip_pixel_) {
      // A physical RGB-D invalid return is unknown, not an obstacle at the camera.
      // Streaming physical depth reserves the top code for a measured far
      // background. It can disprove a near surface but is never an endpoint.
      if (real_world && (*row_ptr == 0 || (dynamic_depth_ && *row_ptr == 65535))) {
        row_ptr += skip_pixel_;
        continue;
      }
      // Convert pixel depth value to metric distance
      depth = (*row_ptr) * inv_factor * (depth_filter_maxdist_ - depth_filter_mindist_) +
              depth_filter_mindist_;
      row_ptr = row_ptr + skip_pixel_;

      // Apply depth range filtering
      if (depth > depth_filter_maxdist_)
        depth = depth_filter_maxdist_;
      else if (depth < depth_filter_mindist_)
        continue;

      // Project pixel to 3D camera coordinates
      pt_cur(0) = (u - cx_) * depth / fx_;
      pt_cur(1) = (v - cy_) * depth / fy_;
      pt_cur(2) = depth;

      // Transform to world coordinates
      pt_world = camera_r * pt_cur + camera_pos_;
      // Do not clamp far pixels to the cutoff: that would create a fake wall.
      if (!withinRange(pt_world.x(),pt_world.y())) continue;
      auto& pt = depth_cloud_->points[proj_points_cnt_++];
      pt.x = pt_world[0];
      pt.y = pt_world[1];
      pt.z = pt_world[2];
    }
  }
  // Discard unused/stale entries and support physical resolutions beyond 640x480.
  if (real_world) depth_cloud_->resize(proj_points_cnt_);
  publishPointCloud(depth_cloud_pub_, depth_cloud_);
}

void MapROS::getObservationObjectsCloud(const std::vector<int>& filter_object_ids)
{
  // Downsample depth cloud for efficient processing
  PointCloud3D::Ptr filtered_depth_cloud(new PointCloud3D());
  pcl::VoxelGrid<Point3D> voxel_filter;
  voxel_filter.setInputCloud(depth_cloud_);
  voxel_filter.setLeafSize(0.1f, 0.1f, 0.1f);
  voxel_filter.filter(*filtered_depth_cloud);

  // Get object bounding boxes and create filter flags
  vector<Eigen::Vector3d> bmins, bmaxs;
  map_->object_map2d_->getObjectBoxes(bmins, bmaxs);
  vector<char> filter_object_flag(bmins.size(), 0);
  for (auto filter_object_id : filter_object_ids) filter_object_flag[filter_object_id] = 1;

  // Use CropBox filter to extract points within object bounding boxes
  pcl::CropBox<Point3D> crop_box_filter;
  crop_box_filter.setInputCloud(filtered_depth_cloud);
  vector<pcl::shared_ptr<PointCloud3D>> observation_clouds;

  for (size_t i = 0; i < bmins.size(); i++) {
    PointCloud3D::Ptr cloud_filtered(new PointCloud3D);
    if (filter_object_flag[i])
      observation_clouds.push_back(cloud_filtered);  // Empty cloud for detected objects
    else {
      // Extract points within bounding box for undetected objects
      double inf = 0.2f;  // Inflation factor for bounding box
      Eigen::Vector4f min_point(bmins[i][0] - inf, bmins[i][1] - inf, bmins[i][2] - inf, 1.0);
      Eigen::Vector4f max_point(bmaxs[i][0] + inf, bmaxs[i][1] + inf, bmaxs[i][2] + inf, 1.0);
      crop_box_filter.setMin(min_point);
      crop_box_filter.setMax(max_point);
      crop_box_filter.filter(*cloud_filtered);
      observation_clouds.push_back(cloud_filtered);
    }
  }

  // Update object map with observation data (using max of 0 and ITM score)
  map_->object_map2d_->inputObservationObjectsCloud(observation_clouds, max(0.0, itm_score_));
}

// Test the actual obstacle samples at their original heights, including
// surfaces for which the newly visible background is floor. A projected
// 2-D free ray alone cannot tell whether it passed above a low obstacle.
void MapROS::updateDepthEvidence(const PointCloud3D& surfaces, int64_t stamp)
{
  cleared_cells_.clear();
  residual_changes_.clear();
  std::map<int, DepthEvidence> current;
  for (const auto& p : surfaces) {
    Eigen::Vector2d xy(p.x, p.y);
    if (!xy.allFinite() || !std::isfinite(p.z) || !map_->isInMap(xy) ||
        (xy-camera_pos_.head<2>()).squaredNorm() > 2.5*2.5) continue;
    Eigen::Vector2i idx;
    map_->posToIndex(xy, idx);
    current[map_->toAddress(idx)].hits.emplace_back(p.x, p.y, p.z);
  }
  const auto& grid=*map_->md_;
  const auto& mp=*map_->mp_;
  const auto measuredFree=[&](int a) {
    return grid.occupancy_buffer_[a]>=mp.clamp_min_log_-1e-3 &&
        grid.occupancy_buffer_[a]<=mp.min_occupancy_log_ &&
        (grid.visited_only_.empty() || !grid.visited_only_[a]) &&
        !grid.virtual_ground_buffer_[a] && !ground_.uncertain[a];
  };
  if (isolated_residuals_) for (auto& [adr,hit] : current) {
    const auto it=depth_evidence_.find(adr);
    if (it!=depth_evidence_.end()) hit.history=it->second.history;
    hit.history.hit(stamp,measuredFree(adr));
    if (grid.suppressed_[adr]) residual_changes_.emplace_back(adr,false);
  }
  const auto classify=[&](int a) {
    if (grid.virtual_ground_buffer_[a] || ground_.uncertain[a] || ground_.raw_high[a])
      return ResidualCell::Protected;
    if (measuredFree(a)) return ResidualCell::Free;
    const auto it=depth_evidence_.find(a);
    return grid.occupancy_buffer_[a]>mp.min_occupancy_log_ &&
        it!=depth_evidence_.end() && it->second.history.transient() ?
        ResidualCell::Candidate : ResidualCell::Protected;
  };
  const Eigen::Matrix3d inverse = camera_q_.toRotationMatrix().transpose();
  const double scale = (depth_filter_maxdist_-depth_filter_mindist_) / k_depth_scaling_factor_;
  auto beyond = [&](const Eigen::Vector3d& hit, bool isolated) {
    if (!withinRange(hit.x(),hit.y())) return false;
    const Eigen::Vector3d q = inverse * (hit - camera_pos_);
    if (q.z() < .15 || q.z() > 2.6) return false;
    const int x = std::lround(fx_*q.x()/q.z()+cx_);
    const int y = std::lround(fy_*q.y()/q.z()+cy_);
    const int edge = 1;
    if (x < edge || x >= depth_image_->cols-edge || y < edge || y >= depth_image_->rows-edge)
      return false;
    return backgroundPatch([&](int u,int v) {
      const auto d=depth_image_->at<uint16_t>(y+v,x+u);
      return d ? d*scale+depth_filter_mindist_ : 0.;
    },q.z()+.12,isolated);
  };
  for (auto& [adr, old] : depth_evidence_) {
    if (current.count(adr) || map_->md_->virtual_ground_buffer_[adr] ||
        map_->md_->occupancy_buffer_[adr] <= map_->mp_->min_occupancy_log_) continue;
    const bool island=isolated_residuals_ && old.history.transient() &&
        isolatedResidual(adr,mp.map_voxel_num_.x(),mp.map_voxel_num_.y(),classify);
    const bool hide=isolated_residuals_ && old.history.observe(island,stamp);
    // Keep the original hit heights in the guard even when the planning
    // layer ignores a residue. A missing centre or any nearer ray vetoes.
    if ((isolated_residuals_ && ground_.raw_high[adr]) ||
        !std::all_of(old.hits.begin(),old.hits.end(),
            [&](const auto& p){return beyond(p,island);})) {
      old.clear_count = 0;
    } else {
      if (!old.clear_count || stamp-old.last_clear > 500000000) {
        old.first_clear = stamp;
        old.clear_count = 0;
      }
      old.last_clear = stamp;
      if (++old.clear_count >= 5 && stamp-old.first_clear >= 400000000) {
        cleared_cells_.insert(adr);
        if (isolated_residuals_ && grid.suppressed_[adr]) residual_changes_.emplace_back(adr,false);
        continue;
      }
    }
    if (isolated_residuals_ && hide!=grid.suppressed_[adr])
      residual_changes_.emplace_back(adr,hide);
    current.emplace(adr,std::move(old));
  }
  depth_evidence_.swap(current);
}

void MapROS::filterPointCloudToXY(int64_t stamp)
{
  // Default ground height assumption (currently set to 0)
  double cur_floor_height = 0.0;
  double virtual_ground = virtual_ground_height_;

  auto t1 = node_->get_clock()->now();
  PointCloud3D::Ptr filtered_cloud_3d(new PointCloud3D());
  PointCloud3D::Ptr down_depth_cloud_3d(new PointCloud3D());
  PointCloud3D::Ptr under_ground_cloud_3d(new PointCloud3D());
  PointCloud2D::Ptr under_ground_cloud_2d(new PointCloud2D());

  // Downsample point cloud for efficient processing
  pcl::VoxelGrid<Point3D> voxel_filter;
  if (height20_) {
    // Do not average a floor or low surface into the obstacle height band.
    PointCloud3D::Ptr high(new PointCloud3D());
    high->reserve(depth_cloud_->size());
    for (const auto& p : depth_cloud_->points)
      if (p.z > static_cast<float>(filter_min_height_) && p.z < filter_max_height_) high->push_back(p);
    voxel_filter.setInputCloud(high);
  } else {
    voxel_filter.setInputCloud(depth_cloud_);
  }
  voxel_filter.setLeafSize(0.04f, 0.04f, 0.1f);  // Different resolution for XY vs Z
  voxel_filter.filter(*down_depth_cloud_3d);

  filtered_depth_cloud2d_->clear();

  // Separate points by height categories
  for (size_t i = 0; i < down_depth_cloud_3d->points.size(); i++) {
    Point3D pt;
    pt.x = down_depth_cloud_3d->points[i].x;
    pt.y = down_depth_cloud_3d->points[i].y;
    pt.z = down_depth_cloud_3d->points[i].z;

    // Points below virtual ground (for virtual ground generation)
    if (down_depth_cloud_3d->points[i].z < cur_floor_height + virtual_ground)
      under_ground_cloud_3d->points.push_back(pt);
    // Points in obstacle height range
    else if ((height20_ || down_depth_cloud_3d->points[i].z > cur_floor_height + filter_min_height_) &&
             down_depth_cloud_3d->points[i].z < cur_floor_height + filter_max_height_)
      filtered_cloud_3d->points.push_back(pt);
  }

  pcl::RadiusOutlierRemoval<Point3D> outrem;

  // Remove outliers from obstacle points (handles noisy depth data from datasets)
  if (!filtered_cloud_3d->points.empty()) {
    outrem.setInputCloud(filtered_cloud_3d);
    outrem.setRadiusSearch(0.3);         // Search radius for neighbors
    outrem.setMinNeighborsInRadius(35);  // Minimum neighbor threshold
    outrem.filter(*filtered_cloud_3d);
  }

  publishPointCloud(filtered_depth_cloud_pub_, filtered_cloud_3d);
  if (dynamic_depth_ && stamp > 0) updateDepthEvidence(*filtered_cloud_3d, stamp);

  // Project 3D obstacle points to 2D for occupancy mapping
  for (auto pt : filtered_cloud_3d->points) {
    Point2D pt_xy;
    pt_xy.x = pt.x;
    pt_xy.y = pt.y;
    filtered_depth_cloud2d_->points.push_back(pt_xy);
  }

  // Remove outliers from under-ground points (handles noisy depth data)
  if (!under_ground_cloud_3d->points.empty()) {
    outrem.setInputCloud(under_ground_cloud_3d);
    outrem.setRadiusSearch(0.21);        // Smaller search radius for ground points
    outrem.setMinNeighborsInRadius(40);  // Higher neighbor threshold
    outrem.filter(*under_ground_cloud_3d);
  }

  // Add virtual ground points to prevent getting stuck when going downstairs
  Eigen::Vector3d euler =
      camera_q_.toRotationMatrix().eulerAngles(2, 1, 0);  // ZYX order: yaw roll pitch
  if (euler[2] < 0)
    euler[2] += M_PI;
  double camera_pitch = euler[2];

  // When camera is pointing down (pitch > 1.5 rad) and under-ground points exist
  if (camera_pitch > 1.5 && !under_ground_cloud_3d->points.empty()) {
    for (auto pt : under_ground_cloud_3d->points) {
      Eigen::Vector3d pt_pos = Eigen::Vector3d(pt.x, pt.y, pt.z);
      Eigen::Vector2d ground_pos;

      // Interpolate ray from camera to point, finding intersection with virtual ground
      if (interpolateLineAtZ(pt_pos, camera_pos_, cur_floor_height + virtual_ground, ground_pos)) {
        Point2D pt_xy;
        pt_xy.x = ground_pos(0);
        pt_xy.y = ground_pos(1);
        filtered_depth_cloud2d_->points.push_back(pt_xy);
        under_ground_cloud_2d->points.push_back(pt_xy);
      }
    }
    map_->inputVirtualGround(under_ground_cloud_2d);
  }

  double filter_time = (node_->get_clock()->now() - t1).seconds();
  if (filter_time > 0.1) {
    RCLCPP_WARN(node_->get_logger(),
        "Filter point cloud time maybe a little long = %.3f ms", filter_time * 1000);
  }
}

bool MapROS::interpolateLineAtZ(
    const Eigen::Vector3d& A, const Eigen::Vector3d& B, double target_z, Eigen::Vector2d& P)
{
  // Check if target_z is between A.z and B.z (intersection possible)
  if ((A.z() - target_z) * (B.z() - target_z) > 0)
    return false;  // target_z not within segment bounds

  // Calculate interpolation parameter t (0 = point A, 1 = point B)
  double t = (target_z - A.z()) / (B.z() - A.z());

  // Linear interpolation for X and Y coordinates
  double x = A.x() + t * (B.x() - A.x());
  double y = A.y() + t * (B.y() - A.y());
  P = Eigen::Vector2d(x, y);
  return true;
}

PointCloud3D::Ptr MapROS::dbscan(const PointCloud3D::Ptr& cloud, double eps, int minPts)
{
  if (cloud->empty()) {
    RCLCPP_ERROR(node_->get_logger(), "[DBSCAN] Input cloud is empty!");
    return nullptr;
  }

  // Build KD-tree for efficient neighbor search
  pcl::search::KdTree<Point3D>::Ptr tree(new pcl::search::KdTree<Point3D>);
  tree->setInputCloud(cloud);
  std::vector<pcl::PointIndices> cluster_indices;

  // Use PCL's EuclideanClusterExtraction to implement DBSCAN-like clustering
  pcl::EuclideanClusterExtraction<Point3D> ec;
  ec.setClusterTolerance(eps);                 // Neighborhood radius
  ec.setMinClusterSize(minPts);                // Minimum points per cluster
  ec.setMaxClusterSize(cloud->points.size());  // Maximum cluster size (full cloud)
  ec.setSearchMethod(tree);                    // Set KD-Tree for neighbor search
  ec.setInputCloud(cloud);                     // Input point cloud
  ec.extract(cluster_indices);                 // Extract clustering results

  // Return null if no clusters found
  if (cluster_indices.empty()) {
    RCLCPP_WARN(node_->get_logger(), "[DBSCAN] No clusters found!");
    return nullptr;
  }

  // Find the largest cluster by counting points
  int largest_cluster_index = -1;
  size_t max_size = 0;
  for (size_t i = 0; i < cluster_indices.size(); ++i) {
    if (cluster_indices[i].indices.size() > max_size) {
      max_size = cluster_indices[i].indices.size();
      largest_cluster_index = i;
    }
  }

  // Create new point cloud containing only the largest cluster
  PointCloud3D::Ptr largest_cluster(new PointCloud3D);
  for (int idx : cluster_indices[largest_cluster_index].indices)
    largest_cluster->points.push_back(cloud->points[idx]);
  return largest_cluster;
}

}  // namespace apexnav_planner
