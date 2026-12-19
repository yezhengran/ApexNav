#ifndef _FAST_EXPLORATION_FSM_H_
#define _FAST_EXPLORATION_FSM_H_

// Third-party libraries
#include <Eigen/Eigen>

// Standard C++ libraries
#include <memory>
#include <string>
#include <vector>
#include <chrono>
#include <set>
#include <unordered_map>
#include <stdexcept>

// ROS2 core
#include <rclcpp/rclcpp.hpp>

// ROS2 message types
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <exploration_manager/active_view.h>
#include <exploration_manager/approach_stability.h>
#include <exploration_manager/frontier_recovery.h>
#include <exploration_manager/frontier_progress.h>
#include <plan_env/msg/review_evidence.hpp>
#include <plan_env/msg/continuous_route.hpp>
#include <plan_env/msg/continuous_status.hpp>
#include <plan_env/msg/scored_review_result.hpp>
#include <plan_env/msg/candidate_comparison.hpp>
#include <plan_env/srv/apply_observation.hpp>
#include <exploration_manager/observation_sequence.h>
#include <visualization_msgs/msg/marker.hpp>

using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector4d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace apexnav_planner {
// Centralized constants for ExplorationFSM (mirrors the style of FSMConstants in fsm2.h)
namespace FSMConstants {
// Timers (s)
constexpr double EXEC_TIMER_DURATION = 0.01;
constexpr double FRONTIER_TIMER_DURATION = 0.25;

// Robot Action
constexpr double ACTION_DISTANCE = 0.25;
constexpr double ACTION_ANGLE = M_PI / 6.0;

// Distances (m)
constexpr double STUCKING_DISTANCE = 0.05;       // consider stuck if movement < this
constexpr double REACH_DISTANCE = 0.20;          // reach object distance
constexpr double SOFT_REACH_DISTANCE = 0.45;     // soft reach distance for object
constexpr double LOCAL_DISTANCE = 0.80;          // local target lookahead
constexpr double FORWARD_DISTANCE = 0.15;        // min clearance for marking obstacles
constexpr double FORCE_DORMANT_DISTANCE = 0.35;  // force dormant frontier if very close
constexpr double MIN_SAFE_DISTANCE = 0.15;       // min safe distance to obstacles

// Counters / thresholds
constexpr int MAX_STUCKING_COUNT = 25;           // max consecutive stuck actions -> stop
constexpr int MAX_STUCKING_NEXT_POS_COUNT = 14;  // times next_pos unchanged while stuck

// Cost weights
constexpr double TARGET_WEIGHT = 150.0;
constexpr double TARGET_CLOSE_WEIGHT_1 = 2000.0;  // penalize moving away
constexpr double TARGET_CLOSE_WEIGHT_2 = 200.0;   // encourage moving closer
constexpr double SAFETY_WEIGHT = 1.0;
constexpr double SAMPLE_NUM = 10.0;  // samples along a step for safety cost

// Visualization / robot marker
constexpr double VIS_SCALE_FACTOR = 1.8;  // multiply by map resolution
constexpr double ROBOT_HEIGHT = 0.15;
constexpr double ROBOT_RADIUS = 0.18;
}  // namespace FSMConstants

class FastPlannerManager;
class ExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;

enum ROS_STATE { INIT, WAIT_TRIGGER, PLAN_ACTION, WAIT_ACTION_FINISH, PUB_ACTION, FINISH };
enum ACTION { STOP, MOVE_FORWARD, TURN_LEFT, TURN_RIGHT, TURN_DOWN, TURN_UP,
              INSPECT, INSPECTION_FAILED, REVIEW_TARGET, COMPARE_CANDIDATES, INSPECTION_NO_ROUTE, OBSERVE };
enum HABITAT_STATE { READY, ACTION_EXEC, ACTION_FINISH, EPISODE_FINISH };

class ExplorationFSM {
private:
  /* Planning Utils */
  rclcpp::Node::SharedPtr node_;
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<ExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  ROS_STATE state_;

  /* ROS2 Utils */
  rclcpp::TimerBase::SharedPtr exec_timer_, vis_timer_, frontier_timer_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr habitat_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr confidence_threshold_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr inspection_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr inspection_ack_pub_;
  ActiveView active_view_;
  bool step_sync_ = false;
  ObservationSequence observation_sequence_;
  rclcpp::Service<plan_env::srv::ApplyObservation>::SharedPtr observation_service_;
  bool review_enabled_ = false, review_replan_ = false, review_lineage_ = false;
  std::unordered_map<int, uint32_t> evidence_revisions_, reviewed_revisions_;
  bool review_stop_ = false, review_preserve_stop_ = false;
  bool review_automatic_ = false, review_pending_automatic_ = false;
  bool review_confidence_ = false;
  bool review_annular_ = false;
  bool review_choice_ = false, review_choice_no_frontier_ = false;
  bool comparison_pending_ = false;
  uint32_t comparison_request_ = 0;
  int comparison_resume_action_ = ACTION::STOP;
  std::set<int> comparison_candidates_;
  std::unordered_map<int, uint32_t> comparison_revisions_;
  std::map<string, int> comparison_cache_;
  string comparison_key_;
  plan_env::msg::CandidateComparison comparison_message_;
  rclcpp::Publisher<plan_env::msg::CandidateComparison>::SharedPtr comparison_pub_, comparison_ack_pub_;
  rclcpp::Subscription<plan_env::msg::CandidateComparison>::SharedPtr comparison_sub_;
  bool maybeCompareCandidates(bool no_frontier = false);
  bool review_fused_ = false, review_pending_inspection_ = false;
  std::set<int> inspection_candidates_;
  int inspection_suppressed_at_ = -1;
  int review_resume_action_ = ACTION::STOP;
  bool review_pending_high_confidence_stop_ = false;
  uint32_t evidence_observation_ = 0;
  std::set<int> reliable_evidence_, conflicting_evidence_, stop_reviewed_;
  int selected_mode_ = -1;
  rclcpp::Subscription<plan_env::msg::ReviewEvidence>::SharedPtr evidence_sub_;
  int review_late_step_ = 350, review_step_ = 0, review_pending_id_ = -1, review_episode_ = 0;
  bool physical_review_ = false;
  bool continuous_ = false, continuous_scan_started_ = false;
  bool stabilize_approach_ = false;
  bool measured_approach_ = false, terminal_route_ = false, approach_wait_ = false;
  std::chrono::steady_clock::time_point wait_since_{};
  int planMeasuredApproach(const Vector2d& base, double yaw);
  bool turn_replan_=false, directional_replan_=false, fallback_path_=false;
  bool body_planning_=false, supervised_retreat_=false, retreat_used_=false;
  std::chrono::steady_clock::time_point retreat_since_{}, forward_block_time_{};
  uint64_t forward_block_route_=0;
  Vector2d forward_block_position_=Vector2d::Zero();
  FrontierRecovery recovery_;
  bool candidate_frontiers_=false;
  bool frontier_approach_=false;
  int observation_target_=-1;
  bool unknown_pivot_=false;
  int frontier_hint_id_=-1;
  Vector2d frontier_hint_=Vector2d::Zero();
  void updateFrontierHint();
  FrontierProgress frontier_progress_;
  double frontier_progress_s_=0.;
  void checkFrontierRoute();
  bool rememberFrontier(int turn,bool measured);
  int validatePhysicalRoute(int result, bool& kept_frontier);
  ApproachStability approach_;
  bool approachStillClear(const vector<Vector2d>& path) const;
  bool confirmedTarget(int id) const;
  bool continuous_paused_ = false, continuous_scan_done_ = false;
  bool visual_recovery_enabled_ = false, visual_recovery_ = false;
  int continuous_scan_direction_ = 1;
  uint64_t continuous_blocked_route_ = 0;
  rclcpp::Subscription<plan_env::msg::ContinuousStatus>::SharedPtr continuous_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr continuous_pause_sub_;
  bool continuous_face_ = false, continuous_sample_pending_ = false;
  double continuous_heading_ = 0, continuous_scan_yaw_ = 0;
  int64_t continuous_odom_ns_ = 0;
  int64_t odom_max_age_ns_ = 250000000;
  std::chrono::steady_clock::time_point continuous_plan_time_{};
  plan_env::msg::ContinuousRoute continuous_route_;
  rclcpp::Publisher<plan_env::msg::ContinuousRoute>::SharedPtr continuous_pub_;
  void continuousTick();
  void continuousHold(const string& reason);
  void continuousMotion(int mode, const string& reason);
  void continuousPublish();
  int review_pending_selection_ = -1;
  Vector2d review_resume_pos_ = Vector2d::Zero();
  vector<Vector2d> review_resume_path_;
  std::set<int> review_fallback_logged_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr review_target_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr review_ack_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr review_result_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr action_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr ros_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr expl_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr expl_result_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr robot_marker_pub_;

  rclcpp::Subscription<plan_env::msg::ScoredReviewResult>::SharedPtr scored_review_sub_;
  void acceptReviewResult(int candidate, int decision);

  /* Action Planner */
  int callActionPlanner(bool* kept_frontier=nullptr);
  int planInspection();
  bool maybeReviewSelected(int exploration_result);
  bool maybeReviewAutomatic();
  bool maybeReviewStop();
  bool requestReview(int id, int exploration_result, const vector<double>& info, bool at_stop,
      bool automatic = false, bool inspection = false);
  int planNextBestAction(Vector2d current_pos, double current_yaw, const vector<Vector2d>& path,
      bool need_safety = true);
  Vector2d selectLocalTarget(
      const Vector2d& current_pos, const vector<Vector2d>& path, const double& local_distance);
  int decideNextAction(double current_yaw, double target_yaw);
  Vector2d computeBestStep(
      const Vector2d& current_pos, double current_yaw, const Vector2d& target_pos);
  double computeActionSafetyCost(const Vector2d& current_pos, const Vector2d& step);
  double computeActionTotalCost(const Vector2d& current_pos, double current_yaw,
      const Vector2d& target_pos, const Vector2d& step);

  /* Helper functions */
  bool updateFrontierAndObject();
  void transitState(ROS_STATE new_state, string pos_call);
  void wrapAngle(double& angle);
  void publishRobotMarker();
  void visualize();
  void clearVisMarker();

  /* ROS2 callbacks */
  void FSMCallback();
  void frontierCallback();
  void triggerCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void habitatStateCallback(const std_msgs::msg::Int32::SharedPtr msg);
  void confidenceThresholdCallback(const std_msgs::msg::Float64::SharedPtr msg);

public:
  ExplorationFSM() = default;
  ~ExplorationFSM() = default;

  void init(rclcpp::Node::SharedPtr node);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

inline void ExplorationFSM::wrapAngle(double& angle)
{
  while (angle < -M_PI) angle += 2 * M_PI;
  while (angle > M_PI) angle -= 2 * M_PI;
}
}  // namespace apexnav_planner

#endif
