// Synthetic only. Run in an isolated ROS domain, without a planner or motor node.
#include <plan_env/map_ros.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <thread>

using namespace std::chrono_literals;
using Map = apexnav_planner::SDFMap2D;

int main(int argc, char** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("async_map_probe");
  for (const auto* key : {"is_real_world","navigation.turn_replan","navigation.step_sync",
       "map_ros/async_mapping","map_ros/publish_occupancy_grid","map_ros/dynamic_depth",
       "map_ros/ground_free"}) node->declare_parameter(key,true);
  node->declare_parameter<std::string>("map_ros/occupancy_source","rgbd");
  node->declare_parameter<std::string>("map_ros/height_policy","observed20");
  node->declare_parameter("map_ros/horizontal_range_m",3.);
  node->declare_parameter("sdf_map.resolution",.05);
  node->declare_parameter("sdf_map.map_size_x",20.);
  node->declare_parameter("sdf_map.map_size_y",20.);
  node->declare_parameter("sdf_map.max_ray_length",4.99);
  node->declare_parameter("sdf_map.obstacles_inflation",.30);
  node->declare_parameter("map_ros/fx",128.);
  node->declare_parameter("map_ros/fy",128.);
  node->declare_parameter("map_ros/cx",64.);
  node->declare_parameter("map_ros/cy",64.);
  node->declare_parameter("map_ros/depth_filter_maxdist",4.99);
  node->declare_parameter("map_ros/depth_filter_mindist",0.);
  node->declare_parameter("map_ros/depth_filter_margin",2);
  node->declare_parameter("map_ros/skip_pixel",1);
  node->declare_parameter("map_ros/k_depth_scaling_factor",65535.);
  node->declare_parameter("map_ros/filter_max_height",1.18);
  Map map;
  map.initMap(node);
  auto inputs=std::make_shared<rclcpp::Node>("async_map_test_stream");
  auto depth=inputs->create_publisher<sensor_msgs::msg::Image>("/map_ros/depth",3);
  auto pose=inputs->create_publisher<nav_msgs::msg::Odometry>("/map_ros/pose",3);
  std::atomic<int> delivered{0};
  std::atomic<bool> busy{false}, observed{false};
  auto updates=inputs->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/grid_map/rgbd_clearance",rclcpp::QoS(1).transient_local(),
      [&](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        if (busy && msg->data.at(202*400+195)==0) ++delivered;
      });
  std::promise<bool> result;
  auto ready=result.get_future();
  auto timer=node->create_wall_timer(10ms,[&]{
    if (observed || !map.observationReady()) return;
    const Eigen::Vector2d a(.22,.12), b(-.22,.12);
    if (map.getOccupancy(a)!=Map::FREE) return;
    observed=true;
    busy=true;
    std::this_thread::sleep_for(700ms);  // Occupy only the planner's callback group.
    busy=false;
    bool stable=map.getOccupancy(b)==Map::UNKNOWN;
    bool advanced=map.observationReady() && map.getOccupancy(b)==Map::FREE;
    result.set_value(stable && advanced && delivered>=4);
  });
  rclcpp::executors::MultiThreadedExecutor spin(rclcpp::ExecutorOptions(),3);
  spin.add_node(node);
  spin.add_node(inputs);
  std::thread thread([&]{spin.spin();});
  for (int n=0;n<80 && ready.wait_for(0ms)!=std::future_status::ready;++n) {
    sensor_msgs::msg::Image img;
    img.header.stamp=inputs->now();
    img.header.frame_id="camera_color_optical_frame";
    img.height=img.width=128;
    img.step=256;
    img.encoding="16UC1";
    img.data.assign(img.height*img.step,0);
    const uint16_t z=std::lround(.76/4.99*65535);
    const int u=busy ? 27 : 101;
    std::memcpy(&img.data[44*img.step+u*2],&z,sizeof(z));
    nav_msgs::msg::Odometry od;
    od.header.stamp=img.header.stamp;
    od.header.frame_id="world";
    od.child_frame_id=img.header.frame_id;
    od.pose.pose.position.z=.76;
    od.pose.pose.orientation.x=1.;
    od.pose.pose.orientation.w=0.;
    pose->publish(od);
    depth->publish(img);
    std::this_thread::sleep_for(80ms);
  }
  spin.cancel();
  thread.join();
  rclcpp::shutdown();
  std::cout<<"clearance updates during 700 ms planning stall: "<<delivered<<std::endl;
  return ready.wait_for(0ms)==std::future_status::ready && ready.get() ? 0 : 1;
}
