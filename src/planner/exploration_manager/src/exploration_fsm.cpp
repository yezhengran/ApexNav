
#include <exploration_manager/exploration_manager.h>
#include <exploration_manager/exploration_fsm.h>
#include <exploration_manager/exploration_data.h>
#include <vis_utils/planning_visualization.h>
#include <plan_env/review_rank.h>
#include <exploration_manager/candidate_choice.h>
#include <exploration_manager/physical_approach.h>
#include <exploration_manager/body_route.h>

using namespace std::chrono_literals;

namespace apexnav_planner {
namespace {
BodyRoute bodyRoute(const SDFMap2D::Ptr& map, const Eigen::Vector2d& base, bool unknown_pivot)
{
  Vector2d origin,size;
  map->getRegion(origin,size);
  BodyRoute body{origin,map->getResolution(),[map](const Eigen::Vector2i& c){return map->bodyRisk(c);},
                 tracerFootprint(map->compactBody())};
  if (map->strictInflation())
    body.center_free=[map](const Eigen::Vector2i& c){return map->planningFree(c);};
  if (unknown_pivot) {
    body.pivot_base=base;
    body.pivot_unknown=[map](const Eigen::Vector2i& c) {
      return map->isInMap(c) && map->getOccupancy(c)==SDFMap2D::UNKNOWN &&
             map->getInflateOccupancy(c)==0 && !map->bodyRisk(c);
    };
  }
  return body;
}

InflationQuery inflationQuery(const SDFMap2D::Ptr& map)
{
  if (!map->physicalGridRouting()) return {};
  return [map](const Eigen::Vector2i& cell){return map->getInflateOccupancy(cell)==1;};
}
}  // namespace

void ExplorationFSM::init(rclcpp::Node::SharedPtr node)
{
  bool first_init = (node_ == nullptr);
  node_ = node;
  fp_.reset(new FSMParam);
  fd_.reset(new FSMData);
  active_view_ = ActiveView();
  if (first_init) {
    node_->declare_parameter("navigation.step_sync", false);
    node_->declare_parameter("navigation.continuous", false);
    node_->declare_parameter("navigation.odom_max_age_ms", 250);
    node_->declare_parameter("navigation.visual_recovery", false);
    node_->declare_parameter("navigation.stabilize_approach", false);
    node_->declare_parameter("navigation.measured_approach", false);
    node_->declare_parameter("navigation.turn_replan", false);
    node_->declare_parameter("navigation.body_planning", false);
    node_->declare_parameter("navigation.candidate_frontiers", false);
    node_->declare_parameter("navigation.frontier_approach", false);
    node_->declare_parameter("navigation.unknown_pivot", false);
    node_->declare_parameter("navigation.supervised_retreat", false);
    node_->declare_parameter("navigation.directional_replan", false);
    node_->declare_parameter("navigation.frontier_progress_s", 0.);
    node_->declare_parameter("navigation.prefer_confirmed_target", false);
    node_->declare_parameter("review.enabled", false);
    node_->declare_parameter("review.late_step", 350);
    node_->declare_parameter("review.lineage", false);
    node_->declare_parameter("review.stop_check", false);
    node_->declare_parameter("review.preserve_stop", false);
    node_->declare_parameter("review.automatic", false);
    node_->declare_parameter("review.fused", false);
    node_->declare_parameter("review.confidence", false);
    node_->declare_parameter("review.annular", false);
    node_->declare_parameter("review.choice", false);
    node_->declare_parameter("review.choice_no_frontier", false);
  }
  node_->get_parameter("review.enabled", review_enabled_);
  physical_review_ = node_->has_parameter("is_real_world") && node_->get_parameter("is_real_world").as_bool();
  node_->get_parameter("navigation.step_sync", step_sync_);
  node_->get_parameter("navigation.continuous", continuous_);
  if (continuous_ && !physical_review_) throw std::invalid_argument("Continuous mode is physical-only");
  stabilize_approach_ = continuous_ && node_->get_parameter("navigation.stabilize_approach").as_bool();
  measured_approach_ = node_->get_parameter("navigation.measured_approach").as_bool();
  if (measured_approach_ && !continuous_)
    throw std::invalid_argument("Measured approach requires continuous physical navigation");
  wait_since_ = {};
  turn_replan_=node_->get_parameter("navigation.turn_replan").as_bool();
  if (turn_replan_ && !measured_approach_)
    throw std::invalid_argument("Frontier recovery requires measured physical approach");
  directional_replan_=node_->get_parameter("navigation.directional_replan").as_bool();
  if (directional_replan_ && !turn_replan_)
    throw std::invalid_argument("Directional replanning requires physical turn recovery");
  frontier_progress_.reset();
  frontier_progress_s_=node_->get_parameter("navigation.frontier_progress_s").as_double();
  if (!std::isfinite(frontier_progress_s_) || frontier_progress_s_<0. ||
      (frontier_progress_s_>0. && (!turn_replan_ || frontier_progress_s_<.5)))
    throw std::invalid_argument("Frontier progress checks require turn replanning and an interval of at least 0.5 s");
  body_planning_=node_->get_parameter("navigation.body_planning").as_bool();
  supervised_retreat_=node_->get_parameter("navigation.supervised_retreat").as_bool();
  retreat_used_=false;
  forward_block_route_=0;
  if ((body_planning_ && !turn_replan_) || (supervised_retreat_ && !body_planning_))
    throw std::invalid_argument("Body planning and supervised retreat require physical recovery");
  recovery_={};
  candidate_frontiers_=node_->get_parameter("navigation.candidate_frontiers").as_bool();
  frontier_approach_=node_->get_parameter("navigation.frontier_approach").as_bool();
  observation_target_=-1;
  unknown_pivot_=node_->get_parameter("navigation.unknown_pivot").as_bool();
  frontier_hint_id_=-1;
  approach_.reset();
  continuous_route_ = plan_env::msg::ContinuousRoute();
  continuous_scan_started_ = continuous_sample_pending_ = false;
  continuous_scan_yaw_ = 0;
  continuous_scan_done_ = continuous_paused_ = false;
  visual_recovery_ = false;
  continuous_scan_direction_ = 1;
  continuous_blocked_route_ = 0;
  continuous_odom_ns_ = 0;
  observation_sequence_.reset();
  node_->get_parameter("review.late_step", review_late_step_);
  node_->get_parameter("review.lineage", review_lineage_);
  node_->get_parameter("review.stop_check", review_stop_);
  node_->get_parameter("review.preserve_stop", review_preserve_stop_);
  node_->get_parameter("review.automatic", review_automatic_);
  node_->get_parameter("review.fused", review_fused_);
  node_->get_parameter("review.confidence", review_confidence_);
  node_->get_parameter("review.annular", review_annular_);
  node_->get_parameter("review.choice", review_choice_);
  node_->get_parameter("review.choice_no_frontier", review_choice_no_frontier_);
  if (review_choice_no_frontier_ && !review_choice_) throw std::invalid_argument("No-frontier choice requires choice review");
  if (review_choice_ && !review_annular_) throw std::invalid_argument("Choice requires annular review");
  comparison_pending_ = false; comparison_request_ = 0;
  comparison_candidates_.clear(); comparison_revisions_.clear(); comparison_cache_.clear();
  if (review_annular_ && !review_confidence_)
    throw std::invalid_argument("Annular review requires confidence review");
  if (review_confidence_ && (!review_fused_ || review_late_step_ != 400))
    throw std::invalid_argument("Confidence profile requires fused review and step 400");
  if (review_fused_ && !review_automatic_)
    throw std::invalid_argument("Fused review requires automatic scheduling");
  if (review_automatic_ && (!review_enabled_ || !review_lineage_ || !step_sync_ || review_stop_))
    throw std::invalid_argument("Automatic review requires linked step-sync mode without STOP review");
  if (review_preserve_stop_ && !review_stop_)
    throw std::invalid_argument("Preserving STOP eligibility requires STOP review");
  if (review_stop_ && (!review_enabled_ || !review_lineage_))
    throw std::invalid_argument("STOP review requires linked selected-target review");
  if (review_late_step_ < 1) throw std::invalid_argument("review.late_step must be positive");
  if (physical_review_ && !(review_choice_ && review_choice_no_frontier_ && step_sync_))
    throw std::invalid_argument("Physical shared FSM requires complete linked-choice step-sync profile");
  review_step_ = 0;
  review_replan_ = false;
  review_pending_id_ = -1;
  review_pending_selection_ = -1;
  review_pending_high_confidence_stop_ = false;
  review_pending_automatic_ = false;
  review_pending_inspection_ = false;
  inspection_candidates_.clear();
  inspection_suppressed_at_ = -1;
  ++review_episode_;
  review_resume_path_.clear();
  review_fallback_logged_.clear();
  evidence_revisions_.clear();
  reviewed_revisions_.clear();
  reliable_evidence_.clear();
  conflicting_evidence_.clear();
  stop_reviewed_.clear();
  evidence_observation_ = 0;
  selected_mode_ = -1;

  /* Initialize main modules */
  expl_manager_.reset(new ExplorationManager);
  expl_manager_->initialize(node_);
  const auto age_ms = node_->get_parameter("navigation.odom_max_age_ms").as_int();
  if (age_ms != 250 && !(age_ms == 400 && continuous_ &&
      expl_manager_->sdf_map_->streamsOccupancy() && !expl_manager_->sdf_map_->usesLaserOccupancy()))
    throw std::invalid_argument("400 ms odometry requires continuous physical RGB-D mapping");
  odom_max_age_ns_ = age_ms * 1000000;
  visual_recovery_enabled_ = node_->get_parameter("navigation.visual_recovery").as_bool();
  if (visual_recovery_enabled_ && age_ms != 400)
    throw std::invalid_argument("Visual recovery requires the 400 ms visual profile");
  if (continuous_ && !expl_manager_->sdf_map_->streamsOccupancy())
    throw std::invalid_argument("Continuous physical mode requires streaming occupancy");
  if (candidate_frontiers_ && (!expl_manager_->sdf_map_->strictInflation() || !body_planning_ ||
                              !continuous_ || !turn_replan_ || frontier_progress_s_<=0.))
    throw std::invalid_argument("Candidate frontiers require strict continuous RGB-D planning");
  if (frontier_approach_ && (!candidate_frontiers_ || !measured_approach_))
    throw std::invalid_argument("Observation poses require candidate-guided measured navigation");
  if (unknown_pivot_ && (!continuous_ || !turn_replan_ || !body_planning_ ||
      !expl_manager_->sdf_map_->strictInflation() || !node_->get_parameter("map_ros/flat_room").as_bool() ||
      !node_->get_parameter("map_ros/blind_zone_free").as_bool()))
    throw std::invalid_argument("Unknown pivot cells require strict flat-room RGB-D navigation");
  expl_manager_->object_map2d_->stop_review_gating_ = review_stop_;
  expl_manager_->object_map2d_->fused_review_gating_ = review_fused_;
  expl_manager_->object_map2d_->confidence_review_ = review_confidence_;
  expl_manager_->object_map2d_->annular_review_ = review_annular_;
  expl_manager_->object_map2d_->choice_review_ = review_choice_;
  expl_manager_->choice_no_frontier_=review_choice_no_frontier_;
  visualization_.reset(new PlanningVisualization(node_));
  fp_->vis_scale_ = expl_manager_->sdf_map_->getResolution() * FSMConstants::VIS_SCALE_FACTOR;

  state_ = ROS_STATE::INIT;

  if (!first_init) return;  // Skip timer/sub/pub creation on re-init (episode reset)

  observation_service_ = node_->create_service<plan_env::srv::ApplyObservation>(
      "/habitat/apply_observation",
      [this](const plan_env::srv::ApplyObservation::Request::SharedPtr request,
             plan_env::srv::ApplyObservation::Response::SharedPtr response) {
        const auto& frame = request->observation;
        response->episode_token = frame.episode_token;
        response->observation_id = frame.observation_id;
        const bool initial = frame.observation_id == 0;
        if (!step_sync_ || !observation_sequence_.accepts(frame.episode_token, frame.observation_id) ||
            (initial ? state_ != ROS_STATE::INIT :
             (state_ != ROS_STATE::WAIT_ACTION_FINISH && state_ != ROS_STATE::FINISH &&
              !(continuous_ && state_ == ROS_STATE::PLAN_ACTION)))) {
          response->reason = "disabled, stale/out-of-order observation, or invalid planner state";
          return;
        }
        const auto& detection = frame.detections;
        if (frame.depth.data.empty() || frame.depth.header.stamp != frame.camera_pose.header.stamp ||
            frame.depth.header.stamp != frame.robot_pose.header.stamp ||
            !std::isfinite(frame.itm_score) || !std::isfinite(frame.confidence_threshold) ||
            detection.point_clouds.size() != detection.confidence_scores.size() ||
            detection.point_clouds.size() != detection.label_indices.size() ||
            (detection.episode_token && (detection.episode_token != frame.episode_token ||
             detection.observation_id != frame.observation_id))) {
          response->reason = "inconsistent observation packet";
          return;
        }
        if (!expl_manager_->sdf_map_->observationReady()) {
          response->reason = expl_manager_->sdf_map_->usesLaserOccupancy() ?
              "waiting for fresh laser occupancy" : "waiting for fresh RGB-D occupancy";
          return;
        }
        auto threshold = std::make_shared<std_msgs::msg::Float64>();
        threshold->data = frame.confidence_threshold;
        confidenceThresholdCallback(threshold);
        if (!expl_manager_->sdf_map_->applyObservation(frame)) {
          response->reason = expl_manager_->sdf_map_->usesLaserOccupancy() ?
              "waiting for fresh laser occupancy" : "waiting for fresh RGB-D occupancy";
          return;
        }
        // A rejected observation must not advance INIT via have_odom_.
        // Delayed inference is spatially projected at exposure time, but must
        // never rewind the live laser pose used for planning or path following.
        if (!continuous_) odometryCallback(std::make_shared<nav_msgs::msg::Odometry>(frame.robot_pose));
        if (continuous_) review_step_ = frame.observation_id;
        observation_sequence_.commit(frame.episode_token, frame.observation_id);
        expl_manager_->object_map2d_->logCandidateScores(frame.observation_id);
        response->accepted = true;
        response->reason = "applied";
        RCLCPP_INFO(node_->get_logger(),
            "[Observation applied] step=%u position=(%.6f,%.6f) itm=%.6f masks=%zu",
            frame.observation_id, fd_->odom_pos_(0), fd_->odom_pos_(1),
            frame.itm_score, detection.point_clouds.size());
      });

  evidence_sub_ = node_->create_subscription<plan_env::msg::ReviewEvidence>(
      "/habitat/review_evidence", 10,
      [this](const plan_env::msg::ReviewEvidence::SharedPtr msg) {
        if (!review_lineage_ || !msg->episode_token ||
            msg->episode_token != expl_manager_->object_map2d_->evidence_episode_token_ ||
            msg->candidate_ids.size() != msg->revisions.size() ||
            msg->observation_id < evidence_observation_) return;
        evidence_observation_ = msg->observation_id;
        reliable_evidence_.clear();
        conflicting_evidence_.clear();
        for (int id : msg->reliable_candidate_ids) if (id > 0) reliable_evidence_.insert(id - 1);
        for (int id : msg->conflicting_candidate_ids) if (id > 0) conflicting_evidence_.insert(id - 1);
        inspection_candidates_.clear();
        if (review_fused_)
          for (int id : msg->inspection_candidate_ids) if (id > 0) inspection_candidates_.insert(id - 1);
        comparison_candidates_.clear();
        auto map = expl_manager_->object_map2d_;
        map->crop_review_candidates_.clear();
        if (review_choice_) {
          for (int id : msg->crop_candidate_ids) if (id > 0) map->crop_review_candidates_.insert(id - 1);
          for (int id : msg->comparison_candidate_ids) if (id > 0) comparison_candidates_.insert(id - 1);
        }
        expl_manager_->no_frontier_candidates_=comparison_candidates_;
        evidence_revisions_.clear();
        for (size_t i = 0; i < msg->candidate_ids.size(); ++i)
          if (msg->candidate_ids[i] > 0 && msg->revisions[i] <= msg->observation_id)
            evidence_revisions_[msg->candidate_ids[i] - 1] = msg->revisions[i];
      });

  /* ROS2 Timer */
  exec_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(FSMConstants::EXEC_TIMER_DURATION),
      std::bind(&ExplorationFSM::FSMCallback, this));
  frontier_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(FSMConstants::FRONTIER_TIMER_DURATION),
      std::bind(&ExplorationFSM::frontierCallback, this));

  /* ROS2 Subscriber */
  trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", 10,
      std::bind(&ExplorationFSM::triggerCallback, this, std::placeholders::_1));
  if (!step_sync_ || continuous_) odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom_world", 10,
      std::bind(&ExplorationFSM::odometryCallback, this, std::placeholders::_1));
  habitat_state_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
      "/habitat/state", 10,
      std::bind(&ExplorationFSM::habitatStateCallback, this, std::placeholders::_1));
  if (!step_sync_) confidence_threshold_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/detector/confidence_threshold", 10,
      std::bind(&ExplorationFSM::confidenceThresholdCallback, this, std::placeholders::_1));

  inspection_ack_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/habitat/inspection_ack", 10);
  inspection_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/habitat/inspection_request", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (!review_enabled_ || review_pending_id_ < 0 ||
            (!msg->data.empty() && msg->data[0] != review_pending_id_ + 1) ||
            !active_view_.set(msg->data)) {
          RCLCPP_ERROR(node_->get_logger(), "Invalid selected-target inspection request");
          return;
        }
        std_msgs::msg::Int32 ack;
        ack.data = active_view_.id;
        inspection_ack_pub_->publish(ack);
      });
  review_target_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/habitat/review_target", 10);
  review_ack_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/habitat/review_ack", 10);
  review_result_sub_ = node_->create_subscription<std_msgs::msg::Int32MultiArray>(
      "/habitat/review_result", 10,
      [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
        if (!review_enabled_ || msg->data.size() != 2 || review_pending_id_ < 0 ||
            msg->data[0] != review_pending_id_ + 1) {
          RCLCPP_ERROR(node_->get_logger(), "Invalid selected-target review result");
          return;
        }
        if (review_confidence_) return;  // No unscored result may bypass the atomic channel.
        acceptReviewResult(msg->data[0], msg->data[1]);
      });

  scored_review_sub_ = node_->create_subscription<plan_env::msg::ScoredReviewResult>(
      "/habitat/scored_review_result", 10,
      [this](const plan_env::msg::ScoredReviewResult::SharedPtr msg) {
        auto map = expl_manager_->object_map2d_;
        if (!validReviewReceipt(review_confidence_, review_pending_id_, msg->candidate_id,
            msg->episode_token, map->evidence_episode_token_, msg->observation_id,
            review_step_, msg->decision, msg->target_confidence)) {
          RCLCPP_ERROR(node_->get_logger(), "Invalid atomic scored review result");
          return;
        }
        // Same callback: the numeric answer is visible before replan/ack.
        ++comparison_revisions_[review_pending_id_];
        map->qwen_confidences_[review_pending_id_] = msg->target_confidence;
        acceptReviewResult(msg->candidate_id, msg->decision);
        map->logCandidateScores(msg->observation_id);
      });

  comparison_pub_ = node_->create_publisher<plan_env::msg::CandidateComparison>("/habitat/comparison_request", 10);
  comparison_ack_pub_ = node_->create_publisher<plan_env::msg::CandidateComparison>("/habitat/comparison_ack", 10);
  comparison_sub_ = node_->create_subscription<plan_env::msg::CandidateComparison>(
      "/habitat/comparison_result", 10, [this](const plan_env::msg::CandidateComparison::SharedPtr msg) {
        if (!review_choice_ || !validComparisonReceipt(comparison_pending_, msg->episode_token, comparison_message_.episode_token,
            msg->observation_id, comparison_message_.observation_id, msg->request_id, comparison_message_.request_id,
            msg->candidate_ids, comparison_message_.candidate_ids, msg->selected_candidate) ||
            msg->reason != comparison_message_.reason) {
          RCLCPP_ERROR(node_->get_logger(), "Invalid/stale comparison result"); return;
        }
        comparison_cache_[comparison_key_] = msg->selected_candidate - 1;
        if (msg->reason=="no_frontier") expl_manager_->no_frontier_preferred_=msg->selected_candidate-1;
        else expl_manager_->object_map2d_->comparison_preferred_ = msg->selected_candidate - 1;
        comparison_pending_ = false;
        fd_->newest_action_ = comparison_resume_action_;
        fd_->final_result_ = FINAL_RESULT::EXPLORE;  // Never STOP at the previous object's goal.
        review_replan_ = true;
        RCLCPP_INFO(node_->get_logger(), "[Comparison selected] request=%u id=%d step=%d",
            msg->request_id, msg->selected_candidate, review_step_);
        comparison_ack_pub_->publish(*msg);
      });

  if (continuous_) continuous_pub_ = node_->create_publisher<plan_env::msg::ContinuousRoute>(
      "/real_world/objectnav/route", 1);

  if (continuous_) continuous_pause_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/real_world/objectnav/perception_pause", 1,
      [this](const std_msgs::msg::Bool::SharedPtr msg) { continuous_paused_ = msg->data; });

  if (continuous_) continuous_status_sub_ = node_->create_subscription<plan_env::msg::ContinuousStatus>(
      "/real_world/objectnav/continuous_status", 1,
      [this](const plan_env::msg::ContinuousStatus::SharedPtr msg) {
        const auto age=node_->get_clock()->now().nanoseconds()-rclcpp::Time(msg->header.stamp).nanoseconds();
        // Independent of the semantic checkpoint. A pause must discard the
        // old path, including its retained approach, before acknowledging it.
        if (visual_recovery_enabled_ && msg->episode_token &&
            msg->episode_token == continuous_route_.episode_token && !msg->blocked &&
            age >= 0 && age <= 300000000 && msg->route_id == continuous_route_.route_id) {
          if (msg->reason == "visual_timeout") {
            visual_recovery_ = true;
            return;
          }
          if (visual_recovery_ && msg->reason == "visual_ready" && msg->stopped &&
              continuous_route_.mode == 0 && continuous_route_.reason == "visual_recovery") {
            visual_recovery_ = false;
            review_replan_ = true;
            fd_->replan_flag_ = true;
            continuous_plan_time_ = std::chrono::steady_clock::time_point{};
            continuousHold("visual_replan");
            return;
          }
        }
        if (forward_block_route_ && !msg->blocked && msg->episode_token &&
            msg->episode_token==continuous_route_.episode_token && msg->route_id==continuous_route_.route_id &&
            age>=0 && age<=300000000 && (msg->reached || msg->reason=="visual_timeout" ||
              (msg->route_id>forward_block_route_ && continuous_route_.mode==1 && !msg->stopped)))
          forward_block_route_=0;
        if (continuous_route_.mode==4 && msg->stopped && msg->reached && !msg->blocked &&
            msg->episode_token && msg->episode_token==continuous_route_.episode_token &&
            msg->route_id==continuous_route_.route_id && age>=0 && age<=300000000 &&
            msg->reason=="retreat_complete") {
          recovery_.attempts=0;
          recovery_.active=recovery_.turning=recovery_.looked_back=false;
          continuousHold("retreat_replan");
          continuous_plan_time_={};
          review_replan_=fd_->replan_flag_=true;
          return;
        }
        if (frontier_progress_.active && msg->reached && !msg->blocked &&
            msg->episode_token && msg->episode_token == continuous_route_.episode_token &&
            msg->route_id == continuous_route_.route_id && age>=0 && age<=300000000) {
          frontier_progress_.reset();
          continuous_plan_time_={};
        }
        if (!msg->blocked || msg->episode_token != continuous_route_.episode_token ||
            msg->route_id != continuous_route_.route_id || msg->route_id == continuous_blocked_route_ ||
            age < 0 || age > 300000000) return;
        continuous_blocked_route_=msg->route_id;
        review_replan_=true; fd_->replan_flag_=true;
        // The motor guard already commands zero when blocked. Invalidate
        // the cached route without resetting its ten-second blockage timer.
        approach_.reset();
        if (turn_replan_ && !active_view_.id &&
            (continuous_route_.mode==1 || continuous_route_.mode==3)) {
          int blocked_turn=0;
          if (directional_replan_) {
            if (msg->reason.rfind("pivot_left_blocked ",0)==0) blocked_turn=1;
            if (msg->reason.rfind("pivot_right_blocked ",0)==0) blocked_turn=-1;
          }
          // Keep the actual commanded endpoint before considering another frontier.
          const bool retry=expl_manager_->sdf_map_->strictInflation() &&
              rememberFrontier(blocked_turn,true);
          if (!retry) recovery_.reject(expl_manager_->ed_->next_pos_,blocked_turn);
          const auto now=std::chrono::steady_clock::now();
          const Vector2d here=fd_->odom_pos_.head<2>();
          if (supervised_retreat_ && continuous_route_.mode==1 &&
              msg->reason.rfind("forward_blocked ",0)==0) {
            forward_block_route_=msg->route_id;
            forward_block_time_=now;
            forward_block_position_=here;
          }
          // Only measured, rejected commands count. Never infer a blockage from
          // a route-search failure, a grid timeout or merely having a straight trail.
          if (!retry && supervised_retreat_ && !retreat_used_ && blocked_turn && forward_block_route_ &&
              msg->route_id>forward_block_route_ && now-forward_block_time_<=10s &&
              (here-forward_block_position_).norm()<=.02 &&
              msg->reason.find(" retreat_available")!=std::string::npos) {
            forward_block_route_=0;
            retreat_used_=true;
            retreat_since_=now;
            continuousMotion(4,"supervised_retreat");
          } else continuousHold("obstacle_replan");
        }
        if (continuous_route_.mode == 2) {
          if (continuous_scan_direction_ > 0) {
            // Only one reverse panorama attempt, still checked by the same
            // full-body collision guard and shared absolute rotation budget.
            continuous_scan_direction_=-1; continuous_scan_yaw_=0;
            continuousMotion(2,"panorama_reverse_clearance");
          } else {
            continuous_scan_done_=true; continuous_scan_started_=false;
            continuousHold("panorama_partial_replan");
            RCLCPP_WARN(node_->get_logger(), "Panorama blocked both ways; plan from partial observed map");
          }
        }
      });

  /* ROS2 Publisher */
  ros_state_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/ros/state", 10);
  expl_state_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/ros/expl_state", 10);
  action_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/habitat/plan_action", 10);
  expl_result_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/ros/expl_result", 10);
  robot_marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/robot", 10);
}

// FSM between ROS and Habitat for action planning and execution
void ExplorationFSM::acceptReviewResult(int candidate, int decision) {
  const bool inconclusive = decision == ObjectMap2D::UNCERTAIN ||
      decision == ObjectMap2D::PENDING_EVIDENCE;
  const bool preserve_stop = review_preserve_stop_ &&
      review_pending_high_confidence_stop_ && inconclusive;
  if (!expl_manager_->object_map2d_->setReviewState(
          review_pending_id_, decision, preserve_stop)) {
    RCLCPP_ERROR(node_->get_logger(), "Invalid selected-target review state");
    return;
  }
  RCLCPP_INFO(node_->get_logger(), "[Review decision] episode=%d id=%d state=%d step=%d",
      review_episode_, candidate, decision, review_step_);
  active_view_ = ActiveView();
  if (review_pending_automatic_) {
    // REVIEW_TARGET is not a simulator motion. Preserve the last real
    // action for the original stuck/arrival logic. A semantic decision
    // about any candidate must never make the current route a STOP target.
    if (!review_pending_inspection_) fd_->newest_action_ = review_resume_action_;
    if (!inconclusive || review_fused_) {
      fd_->final_result_ = FINAL_RESULT::EXPLORE;
      fd_->replan_flag_ = true;
      review_replan_ = true;
    }
    std_msgs::msg::Int32 ack;
    ack.data = candidate;
    review_pending_id_ = -1;
    review_pending_automatic_ = false;
    review_pending_inspection_ = false;
    review_ack_pub_->publish(ack);
    return;
  }
  expl_manager_->ed_->next_pos_ = review_resume_pos_;
  expl_manager_->ed_->next_best_path_ = review_resume_path_;
  const bool fallback = (!physical_review_ && review_step_ >= review_late_step_) ||
      review_pending_selection_ == EXPL_RESULT::SEARCH_SUSPICIOUS_OBJECT ||
      review_pending_selection_ == EXPL_RESULT::SEARCH_EXTREME;
  if (preserve_stop)
    RCLCPP_INFO(node_->get_logger(), "[Review preserve STOP] episode=%d id=%d state=%d step=%d",
        review_episode_, candidate, decision, review_step_);
  if (inconclusive && fallback &&
      review_fallback_logged_.insert(review_pending_id_).second)
    RCLCPP_INFO(node_->get_logger(), "[Review fallback] episode=%d id=%d reason=%s step=%d",
        review_episode_, candidate,
        review_step_ >= review_late_step_ ? "step_budget" : "no_passable_frontier", review_step_);
  fd_->final_result_ = (decision == ObjectMap2D::CONFIRMED ||
      (inconclusive && (fallback || preserve_stop))) ?
      FINAL_RESULT::SEARCH_OBJECT : FINAL_RESULT::EXPLORE;
  fd_->replan_flag_ = true;
  review_replan_ = true;  // A revoked target must not reuse its old route.
  std_msgs::msg::Int32 ack;
  ack.data = candidate;
  review_pending_id_ = -1;
  review_pending_high_confidence_stop_ = false;
  // SEARCH_OBJECT returns through the original arrival checks; never issue STOP here.
  review_ack_pub_->publish(ack);
}

// Continuous mode shares the final semantic planner; only its transport and
// execution cadence change. The sensor bridge supplies live environmental poses.
void ExplorationFSM::continuousHold(const string& reason)
{
  frontier_progress_.reset();
  if (reason != "target_path_recheck") approach_.reset();
  if (continuous_route_.mode != 0 || continuous_route_.reason != reason) {
    ++continuous_route_.route_id;
    continuous_route_.mode = 0;
    continuous_route_.points.clear();
    continuous_route_.reason = reason;
  }
}

bool ExplorationFSM::confirmedTarget(int id) const
{
  const auto& objects = expl_manager_->object_map2d_;
  return id >= 0 && objects->reviewState(id) == ObjectMap2D::CONFIRMED &&
      objects->reviewEligible(id, false);
}

bool ExplorationFSM::approachStillClear(const vector<Vector2d>& path) const
{
  const auto& map = expl_manager_->sdf_map_;
  const auto base=fd_->odom_pos_.head<2>();
  if (body_planning_ && !bodyRoute(map,base,unknown_pivot_).path(base,fd_->odom_yaw_,path))
    return false;
  return approachClear(fd_->odom_pos_.head<2>(), path, map->getResolution(),
      [&](const Vector2d& p) { Eigen::Vector2i cell; map->posToIndex(p,cell); return cell; },
      [&](const Eigen::Vector2i& cell) {
        return map->planningFree(cell);
      });
}

void ExplorationFSM::continuousMotion(int mode, const string& reason)
{
  if (stabilize_approach_ && mode == 1 && reason == "navigation") {
    if (!confirmedTarget(approach_.target)) approach_.reset();
    const auto& ed = expl_manager_->ed_;
    const int id = ed->selected_object_id_;
    const int confirmed = selected_mode_ == EXPL_RESULT::SEARCH_BEST_OBJECT && confirmedTarget(id) ? id : -1;
    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto decision = approach_.select(confirmed, selected_mode_ == EXPL_RESULT::EXPLORATION,
        ed->next_best_path_, now, [this](const auto& path) { return approachStillClear(path); });
    if (decision == ApproachStability::KEEP) return;  // Same immutable route ID, fresh heartbeat.
    if (decision == ApproachStability::WAIT) {
      continuousHold("target_path_recheck");
      return;
    }
  } else {
    approach_.reset();
  }
  ++continuous_route_.route_id;
  continuous_route_.mode = mode;
  continuous_route_.reason = reason;
  continuous_route_.heading = continuous_heading_;
  continuous_route_.rotation = continuous_scan_direction_*std::min(2*M_PI, std::max(0., 2*M_PI-continuous_scan_yaw_));
  continuous_route_.points.clear();
  if (mode == 1) for (const auto& p : expl_manager_->ed_->next_best_path_) {
    geometry_msgs::msg::Point point; point.x=p.x(); point.y=p.y();
    continuous_route_.points.push_back(point);
  }
  frontier_progress_.reset();
  const bool observation=frontier_approach_ && mode==1 && reason=="measured_approach";
  observation_target_=observation ? expl_manager_->ed_->selected_object_id_ : -1;
  const bool explore=mode==1 && (observation || reason=="alternate_frontier" ||
      (reason=="navigation" && selected_mode_==EXPL_RESULT::EXPLORATION));
  const bool turn=mode==3 && reason=="turn_to_replan";
  if (frontier_progress_s_>0. && (explore || turn)) {
    frontier_progress_.start(expl_manager_->ed_->next_best_path_,turn,continuous_heading_,
        fd_->odom_yaw_,std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
  }
}

bool ExplorationFSM::rememberFrontier(int turn,bool measured)
{
  if (!frontier_progress_.active || frontier_progress_.path.size()<2) return false;
  const auto& path=frontier_progress_.path;
  const Vector2d base=fd_->odom_pos_.head<2>();
  if ((path.back()-base).norm()<.08) return false;
  double bearing=frontier_progress_.heading;
  size_t next=1;
  if (!frontier_progress_.turning) {
    double best=std::numeric_limits<double>::infinity();
    for (size_t i=1;i<path.size();++i) {
      const Vector2d d=path[i]-path[i-1];
      if (d.squaredNorm()<1e-10) continue;
      const double t=std::clamp((base-path[i-1]).dot(d)/d.squaredNorm(),0.,1.);
      const double e=(base-path[i-1]-t*d).squaredNorm();
      if (e<=best) {best=e;next=i;bearing=SweptSearch::angle(d);}
    }
  }
  // A bend behind the vehicle must not reappear as a rejoin point.
  SweptSearch::Path remaining{base};
  remaining.insert(remaining.end(),path.begin()+next,path.end());
  return recovery_.retry(remaining,bearing,turn,measured);
}

void ExplorationFSM::checkFrontierRoute()
{
  const auto& map=expl_manager_->sdf_map_;
  const Vector2d base=fd_->odom_pos_.head<2>();
  const double now=std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  const bool turn_blocked=body_planning_ && frontier_progress_.turning &&
      !bodyRoute(map,base,unknown_pivot_).pivot(base,fd_->odom_yaw_,frontier_progress_.heading);
  const auto decision=turn_blocked ? FrontierProgress::INVALID :
      frontier_progress_.check(base,fd_->odom_yaw_,now,frontier_progress_s_,
      [&](const auto& suffix) {
        // The first projected point is a cross-track correction, not a new turn.
        if (body_planning_ && !bodyRoute(map,base,unknown_pivot_).path(base,fd_->odom_yaw_,suffix,2)) return false;
        return approachClear(base,suffix,map->getResolution(),
            [&](const Vector2d& p) { Eigen::Vector2i c; map->posToIndex(p,c); return c; },
            [&](const Eigen::Vector2i& cell) { return map->planningFree(cell); },0.);
      }, observation_target_>=0 ? .03 : .08);
  if (decision==FrontierProgress::KEEP) return;
  RCLCPP_INFO(node_->get_logger(),"Re-evaluate frontier route %lu: %s",
      static_cast<unsigned long>(continuous_route_.route_id),
      decision==FrontierProgress::REACHED ? "reached" :
      decision==FrontierProgress::INVALID ? "path invalid" : "progress timeout");
  const bool stalled=decision==FrontierProgress::STALLED;
  if (body_planning_ && (decision==FrontierProgress::INVALID || (map->strictInflation() && stalled))) {
    if (map->strictInflation() && !rememberFrontier(0,stalled) && !frontier_progress_.path.empty())
      recovery_.reject(frontier_progress_.path.back());
    recovery_.active=recovery_.turning=false;
    review_replan_=true;
    continuousHold("footprint_replan");
  }
  frontier_progress_.reset();
  continuous_plan_time_={};
}

void ExplorationFSM::continuousPublish()
{
  const auto now = node_->get_clock()->now();
  if ((now-rclcpp::Time(continuous_route_.header.stamp)).seconds() < .1) return;
  if (approach_.retained && (!confirmedTarget(approach_.target) ||
      !approachStillClear(approach_.path))) {
    // A new grid can invalidate the retained path between planning ticks.
    // The latest same-object proposal is usable only after a fresh check.
    const auto& ed = expl_manager_->ed_;
    const double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now()-continuous_plan_time_).count();
    if (age >= 0. && age < .5 && selected_mode_ == EXPL_RESULT::SEARCH_BEST_OBJECT &&
        ed->selected_object_id_ == approach_.target && confirmedTarget(approach_.target) &&
        approachStillClear(ed->next_best_path_)) {
      approach_.reset();
      continuousMotion(1, "navigation");
    } else {
      continuousHold("approach_invalidated");
      review_replan_ = true;
    }
  }
  // Frontier routes are checked in checkFrontierRoute. A target, inspection
  // or remote-view route also needs a fresh grid check between 0.5 s plans.
  const auto& map=expl_manager_->sdf_map_;
  if (map->strictInflation() && !frontier_progress_.active && continuous_route_.mode==1) {
    const Vector2d base=fd_->odom_pos_.head<2>();
    const auto body=bodyRoute(map,base,unknown_pivot_);
    FrontierProgress remaining;
    std::vector<Vector2d> path;
    for (const auto& p:continuous_route_.points) path.emplace_back(p.x,p.y);
    remaining.start(path,false,0.,fd_->odom_yaw_,0.);
    const auto decision=remaining.check(base,fd_->odom_yaw_,0.,1.,[&](const auto& suffix) {
      return body.path(base,fd_->odom_yaw_,suffix,2);
    });
    if (decision==FrontierProgress::INVALID ||
        (decision==FrontierProgress::REACHED && !body.centerLine(base,path.back()))) {
      continuousHold("strict_target_replan");
      review_replan_=true;
      continuous_plan_time_={};
    }
  }
  continuous_route_.header.frame_id = "world";
  continuous_route_.header.stamp = now;
  continuous_route_.episode_token = expl_manager_->object_map2d_->evidence_episode_token_;
  continuous_pub_->publish(continuous_route_);
}

void ExplorationFSM::continuousTick()
{
  std_msgs::msg::Int32 state; state.data=state_; ros_state_pub_->publish(state);
  const auto age = node_->get_clock()->now().nanoseconds()-continuous_odom_ns_;
  const bool stale_odom = !continuous_odom_ns_ || age < 0 || age > odom_max_age_ns_;
  if (stale_odom || !expl_manager_->sdf_map_->observationReady()) {
    const char* odom_reason = odom_max_age_ns_ == 400000000 ?
        "waiting_for_fresh_rgbd_pose" : "waiting_for_fresh_laser";
    continuousHold(stale_odom ? odom_reason : "waiting_for_fresh_occupancy");
    continuousPublish(); return;
  }
  if (visual_recovery_) { continuousHold("visual_recovery"); continuousPublish(); return; }
  if (continuous_paused_) { continuousHold("perception_checkpoint"); continuousPublish(); return; }
  if (continuous_route_.mode==4 && state_==ROS_STATE::PLAN_ACTION) {
    if (std::chrono::steady_clock::now()-retreat_since_>60s) {
      continuousHold("retreat_timeout");
      transitState(FINISH,"retreat_timeout");
    }
    continuousPublish();
    return;
  }
  if (state_ == ROS_STATE::INIT) {
    continuousHold("initial_observation");
    if (fd_->have_odom_ && fd_->have_confidence_) transitState(WAIT_TRIGGER,"continuous_init");
  } else if (state_ == ROS_STATE::WAIT_TRIGGER) {
    continuousHold("waiting_for_trigger");
  } else if (state_ == ROS_STATE::FINISH) {
    continuousHold("planner_finished");
    if (!fd_->have_finished_) {
      fd_->have_finished_=true;
      std_msgs::msg::Int32 action; action.data=ACTION::STOP; action_pub_->publish(action);
    }
  } else if (state_ == ROS_STATE::WAIT_ACTION_FINISH) {
    continuousHold("semantic_checkpoint");
  } else if (state_ == ROS_STATE::PLAN_ACTION) {
    const auto now = std::chrono::steady_clock::now();
    // Validate against each current snapshot before a route heartbeat.
    // Invalid paths and arrivals bypass the ordinary semantic tick.
    if (frontier_progress_.active) checkFrontierRoute();
    if (std::chrono::duration<double>(now-continuous_plan_time_).count() >= .5) {
      continuous_plan_time_=now;
      fd_->start_pt_=fd_->odom_pos_; fd_->start_yaw_(0)=fd_->odom_yaw_;
      continuous_face_=false;
      terminal_route_=approach_wait_=false;
      fallback_path_=false;
      if (continuous_scan_yaw_ >= 2*M_PI-.02) { continuous_scan_yaw_=2*M_PI; continuous_scan_started_=false; continuous_scan_done_=true; }
      bool checkpoint=maybeReviewAutomatic();
      const bool prefer_target = node_->get_parameter("navigation.prefer_confirmed_target").as_bool();
      // A single initial crop below the direct review threshold needs a
      // second real observation for fusion. Do this once before turning away.
      if (prefer_target && !checkpoint && !continuous_scan_started_ && !continuous_scan_done_ &&
          !active_view_.id && review_step_ == 0 && reviewed_revisions_.empty() &&
          !evidence_revisions_.empty()) {
        fd_->newest_action_ = ACTION::OBSERVE;
        checkpoint = true;
      }
      // A physical panorama is for discovery. Once the normal review and
      // path checks succeed, let the shared planner select the approach now.
      if (prefer_target && !checkpoint && !continuous_scan_done_ && !active_view_.id &&
          expl_manager_->reachableConfirmedTarget(fd_->odom_pos_) >= 0) {
        continuous_scan_started_ = false;
        continuous_scan_done_ = true;
        review_replan_ = true;
        RCLCPP_INFO(node_->get_logger(), "Leaving panorama for a reachable confirmed target");
      }
      if (!checkpoint && !continuous_scan_done_ && !active_view_.id) {
        continuous_scan_started_=true;
        updateFrontierAndObject();
        if (continuous_route_.mode != 2) continuousMotion(2,"initial_panorama");
      } else if (!checkpoint) {
        bool kept_frontier=false;
        if (candidate_frontiers_) updateFrontierHint();
        fd_->final_result_=callActionPlanner(&kept_frontier);
        if (turn_replan_ && !kept_frontier)
          fd_->final_result_=validatePhysicalRoute(fd_->final_result_,kept_frontier);
        if (!approach_wait_) wait_since_={};
        if (kept_frontier) {
          visualize();
          continuousPublish();
          return;
        }
        std_msgs::msg::Int32 result; result.data=fd_->final_result_; expl_state_pub_->publish(result);
        if (fd_->final_result_ != FINAL_RESULT::EXPLORE && fd_->final_result_ != FINAL_RESULT::SEARCH_OBJECT) {
          continuousHold("planner_finished"); transitState(FINISH,"continuous_result");
        } else if (approach_wait_) continuousHold("waiting_for_measured_approach");
        else if (fallback_path_) continuousMotion(continuous_face_ ? 3 : 1,
            continuous_face_ ? "turn_to_replan" : "alternate_frontier");
        else if (terminal_route_) continuousMotion(continuous_face_ ? 3 : 1,"measured_approach");
        else if (fd_->newest_action_ >= ACTION::INSPECT) checkpoint=true;
        else continuousMotion(continuous_face_ ? 3 : 1, active_view_.id ? "active_view" : "navigation");
      }
      if (checkpoint) {
        continuousHold("semantic_checkpoint");
        std_msgs::msg::Int32 action; action.data=fd_->newest_action_; action_pub_->publish(action);
        transitState(WAIT_ACTION_FINISH,"continuous_semantic");
      }
      visualize();
    }
  }
  continuousPublish();
}

void ExplorationFSM::FSMCallback()
{
  if (continuous_) { continuousTick(); return; }
  exec_timer_->cancel();
  std_msgs::msg::Int32 ros_state_msg;
  ros_state_msg.data = state_;
  ros_state_pub_->publish(ros_state_msg);
  switch (state_) {
    case ROS_STATE::INIT: {
      // Wait for odometry and target confidence threshold
      if (!fd_->have_odom_ || !fd_->have_confidence_) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "No odom || No target confidence threshold.");
        exec_timer_->reset();
        return;
      }
      // Go to WAIT_TRIGGER when prerequisites are ready
      clearVisMarker();
      transitState(ROS_STATE::WAIT_TRIGGER, "FSM");
      break;
    }

    case ROS_STATE::WAIT_TRIGGER: {
      // Do nothing but wait for trigger
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "Wait for trigger.");
      break;
    }

    case ROS_STATE::FINISH: {
      if (!fd_->have_finished_) {
        fd_->have_finished_ = true;
        clearVisMarker();
        std_msgs::msg::Int32 action_msg;
        action_msg.data = ACTION::STOP;
        action_pub_->publish(action_msg);
      }
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "Finish One Episode!!!");
      break;
    }

    case ROS_STATE::PLAN_ACTION: {
      // Review qualified cached frames even during the initial scan. This does
      // not consume a motion, increment the scan counter, or change arrival.
      if (maybeReviewAutomatic()) {
        transitState(ROS_STATE::PUB_ACTION, "automatic_review");
        break;
      }
      // Initial action sequence: perform orientation calibration turns
      // A fixed physical camera cannot execute Habitat's pitch actions. Keep
      // the initial panorama with twenty measured 18-degree base turns instead.
      const int initial_actions = physical_review_ ? 20 : 26;
      if (fd_->init_action_count_ < initial_actions && !(review_fused_ && active_view_.id)) {
        if (physical_review_)
          fd_->newest_action_ = ACTION::TURN_LEFT;
        else if (fd_->init_action_count_ < 1)
          fd_->newest_action_ = ACTION::TURN_DOWN;
        else if (fd_->init_action_count_ < 1 + 12)
          fd_->newest_action_ = ACTION::TURN_LEFT;
        else if (fd_->init_action_count_ < 1 + 12 + 1)
          fd_->newest_action_ = ACTION::TURN_UP;
        else
          fd_->newest_action_ = ACTION::TURN_LEFT;
        RCLCPP_WARN(node_->get_logger(), "Init Mode Process -----> (%d/%d)", fd_->init_action_count_, initial_actions);
        fd_->init_action_count_++;
        transitState(ROS_STATE::PUB_ACTION, "FSM");
        updateFrontierAndObject();
      }
      else {
        // Main planning phase: determine robot pose and call action planner
        fd_->start_pt_ = fd_->odom_pos_;
        fd_->start_yaw_(0) = fd_->odom_yaw_;

        auto t1 = node_->get_clock()->now();
        fd_->final_result_ = callActionPlanner();
        double call_action_planner_time = (node_->get_clock()->now() - t1).seconds();
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
            "[Calculating Time] Planning process time = %.3f s", call_action_planner_time);

        std_msgs::msg::Int32 expl_state_msg;
        expl_state_msg.data = fd_->final_result_;
        expl_state_pub_->publish(expl_state_msg);
        if (fd_->final_result_ == FINAL_RESULT::EXPLORE ||
            fd_->final_result_ == FINAL_RESULT::SEARCH_OBJECT)
          transitState(ROS_STATE::PUB_ACTION, "FSM");
        else
          transitState(ROS_STATE::FINISH, "FSM");
      }
      visualize();
      break;
    }

    case ROS_STATE::PUB_ACTION: {
      std_msgs::msg::Int32 action_msg;
      action_msg.data = fd_->newest_action_;
      action_pub_->publish(action_msg);
      transitState(ROS_STATE::WAIT_ACTION_FINISH, "FSM");
      break;
    }

    case ROS_STATE::WAIT_ACTION_FINISH: {
      exec_timer_->reset();
      break;
    }
  }
  exec_timer_->reset();
}

void ExplorationFSM::updateFrontierHint()
{
  const auto& objects=expl_manager_->object_map2d_;
  int best=-1;
  bool confirmed=false;
  double score=-1.;
  for (int id=0;id<objects->candidateCount();++id) {
    const auto state=objects->reviewState(id);
    vector<double> data;
    if (state==ObjectMap2D::REJECTED || !objects->reviewEligible(id,false) ||
        !objects->reviewInfo(id,data) || data[1]<=0.) continue;
    const bool positive=state==ObjectMap2D::CONFIRMED;
    if (best>=0 && (confirmed!=positive ? confirmed : data[1]<=score)) continue;
    best=id;
    confirmed=positive;
    score=data[1];
    frontier_hint_={data[3],data[4]};
  }
  if (best==frontier_hint_id_) return;
  frontier_hint_id_=best;
  // Reconsider a held exploration route once on acquisition/rejection. A
  // new pose or score for the same object must not cause steering chatter.
  if (frontier_progress_.active || recovery_.active || recovery_.turning) {
    frontier_progress_.reset();
    recovery_.active=recovery_.turning=false;
    recovery_.pending.clear();
    review_replan_=true;
  }
  RCLCPP_INFO(node_->get_logger(),"Frontier hint id=%d fusion=%.3f",best+1,score);
}

int ExplorationFSM::validatePhysicalRoute(int result, bool& kept_frontier)
{
  if (result==FINAL_RESULT::REACH_OBJECT || result==FINAL_RESULT::STUCKING ||
      (active_view_.id && !expl_manager_->sdf_map_->strictInflation()) ||
      (result!=FINAL_RESULT::NO_FRONTIER && fd_->newest_action_>=ACTION::INSPECT))
    return result;
  auto& ed=expl_manager_->ed_;
  const auto& map=expl_manager_->sdf_map_;
  const Vector2d base=fd_->odom_pos_.head<2>();
  const auto index=[&](const Vector2d& p){Eigen::Vector2i c;map->posToIndex(p,c);return c;};
  const auto free=[&](const Eigen::Vector2i& c){
    return map->planningFree(c);
  };
  auto& r=recovery_;
  if (!r.needs_turn && !r.turning && approach_wait_) return result;
  // Don't immediately send another frontier path already inside the
  // follower's arrival tolerance. Keep the separate final approach tolerance.
  const double min_leg=frontier_progress_s_>0. && result==FINAL_RESULT::EXPLORE ? .08 : .03;
  const auto footprint=bodyRoute(map,base,unknown_pivot_);
  SweptSearch search{footprint};
  const bool strict=map->strictInflation();
  if (frontier_approach_ && terminal_route_ && !continuous_face_ && observation_target_>=0 &&
      observation_target_==ed->selected_object_id_ && frontier_progress_.active &&
      continuous_route_.reason=="measured_approach" && !r.needs_turn) {
    // The live guard already checked the untraversed suffix this tick.
    // Keep the route ID across fresh observations of the same target.
    ed->next_best_path_=frontier_progress_.path;
    ed->next_pos_=frontier_progress_.path.back();
    kept_frontier=true;
    return result;
  }
  if (strict && !r.pending.empty()) {
    if (result==FINAL_RESULT::SEARCH_OBJECT || active_view_.id) r.pending.clear();
    else {
      auto path=r.retryPath(search,base,fd_->odom_yaw_);
      RCLCPP_INFO(node_->get_logger(),"Same frontier (%.3f,%.3f) checked %d bends, route points=%zu",
                  r.goal.x(),r.goal.y(),search.checked,path.size());
      if (!path.empty()) {
        ed->next_best_path_=std::move(path);
        ed->next_pos_=r.goal;
        ed->selected_object_id_=-1;
        selected_mode_=EXPL_RESULT::EXPLORATION;
        fd_->newest_action_=ACTION::MOVE_FORWARD;
        fallback_path_=true;
        continuous_face_=terminal_route_=approach_wait_=false;
        return FINAL_RESULT::EXPLORE;
      }
    }
  }
  if (frontier_hint_id_>=0 && !frontier_progress_.active && r.active && (base-r.goal).norm()<.15) {
    r.reject(r.goal);
    r.needs_turn=r.looked_back=false;
    r.attempts=0;
  }
  if (frontier_hint_id_>=0 && !active_view_.id && !frontier_progress_.active &&
      !r.turning && !r.active && !approach_wait_ &&
      (result==FINAL_RESULT::EXPLORE || result==FINAL_RESULT::NO_FRONTIER)) {
    Vector2d origin,size;
    map->getRegion(origin,size);
    auto guided=r.plan(base,fd_->odom_yaw_,origin,map->getResolution(),free,
        [&](const Eigen::Vector2i& c){return map->isInMap(c) && map->getOccupancy(c)==SDFMap2D::UNKNOWN;},
        inflationQuery(map),[&](const Eigen::Vector2i& c){return map->visitedOnly(c);},
        {},&search,&frontier_hint_);
    if (!guided.empty()) {
      if (r.needs_turn && ++r.attempts>3) return FINAL_RESULT::STUCKING;
      r.needs_turn=false;
      r.preferred_turn=0;
      RCLCPP_INFO(node_->get_logger(),"Candidate frontier id=%d target=(%.3f,%.3f) range=%.3f -> %.3f m",
          frontier_hint_id_+1,frontier_hint_.x(),frontier_hint_.y(),
          (base-frontier_hint_).norm(),(r.goal-frontier_hint_).norm());
      ed->next_best_path_=std::move(guided);
      ed->next_pos_=r.goal;
      ed->selected_object_id_=-1;
      selected_mode_=EXPL_RESULT::EXPLORATION;
      fd_->newest_action_=ACTION::MOVE_FORWARD;
      fallback_path_=true;
      continuous_face_=terminal_route_=false;
      return FINAL_RESULT::EXPLORE;
    }
  }
  if (strict && !r.needs_turn && !continuous_face_ && !approach_wait_ &&
      result!=FINAL_RESULT::NO_FRONTIER && ed->next_best_path_.size()>=2) {
    auto path=search.connect(base,fd_->odom_yaw_,ed->next_best_path_);
    if (!path.empty()) {
      ed->next_best_path_=std::move(path);
      ed->next_pos_=ed->next_best_path_.back();
    }
  }
  const auto fits=[&](const std::vector<Vector2d>& path) {
    return footprint.path(base,fd_->odom_yaw_,path);
  };
  const bool ordinary=result!=FINAL_RESULT::NO_FRONTIER && !approach_wait_ &&
      (selected_mode_!=EXPL_RESULT::SEARCH_EXTREME || terminal_route_) &&
      (!body_planning_ || (continuous_face_ ?
         footprint.pivot(base,fd_->odom_yaw_,continuous_heading_) : fits(ed->next_best_path_))) &&
      !r.excluded(ed->next_pos_) && (continuous_face_ ||
        approachClear(base,ed->next_best_path_,map->getResolution(),index,free,min_leg));
  if (strict && active_view_.id) {
    if (!ordinary) fd_->newest_action_=ACTION::INSPECTION_FAILED;
    return result;
  }
  if (ordinary && !r.needs_turn && !r.turning && (!r.active || terminal_route_)) {
    r.active=false;
    return result;
  }
  terminal_route_=approach_wait_=continuous_face_=false;
  approach_.reset();
  // A still-visible target can outrank exploration but fail the physical
  // route check again. Keep the already validated recovery instead of
  // reissuing the same turn or searching for its approach every 0.5 s.
  if (frontier_progress_.active && !r.needs_turn &&
      ((r.turning && continuous_route_.reason=="turn_to_replan") ||
       (r.active && continuous_route_.reason=="alternate_frontier"))) {
    ed->next_best_path_=frontier_progress_.path;
    ed->next_pos_=r.goal;
    ed->selected_object_id_=-1;
    selected_mode_=EXPL_RESULT::EXPLORATION;
    fd_->newest_action_=ACTION::MOVE_FORWARD;
    kept_frontier=true;
    return FINAL_RESULT::EXPLORE;
  }
  if (r.active && (base-r.goal).norm()<.15) {
    r.reject(r.goal);
    r.needs_turn=false;
    r.looked_back=false;
    r.attempts=0;
  }
  if (r.turning && std::abs(std::remainder(r.heading-fd_->odom_yaw_,2*M_PI))<=.08)
    r.turning=false;
  if (body_planning_ && r.turning && !footprint.pivot(base,fd_->odom_yaw_,r.heading))
    r.active=r.turning=false;
  if (!r.turning) {
    Vector2d origin,size;
    map->getRegion(origin,size);
    auto path=r.plan(base,fd_->odom_yaw_,origin,map->getResolution(),free,
        [&](const Eigen::Vector2i& c){return map->isInMap(c) && map->getOccupancy(c)==SDFMap2D::UNKNOWN;},
        inflationQuery(map), [&](const Eigen::Vector2i& c){return map->visitedOnly(c);},
        body_planning_ ? std::function<bool(const std::vector<Vector2d>&)>(fits) : nullptr,
        strict ? &search : nullptr);
    if (strict) RCLCPP_INFO(node_->get_logger(),"Frontier search checked %d bends, detours=%d, points=%zu",
                            search.checked,search.detours,path.size());
    if (r.needs_turn && ++r.attempts>3) {
      RCLCPP_WARN(node_->get_logger(),"Frontier recovery exhausted after %d blocks",r.attempts);
      return FINAL_RESULT::STUCKING;
    }
    if (path.empty()) {
      // A single look back can reveal a different opening. Only issue FACE,
      // and only from a clear cell. The executor checks the whole swept body.
      if (r.looked_back || !(unknown_pivot_ ? footprint.centerAllowed(index(base),true)
                                             : free(index(base)))) return FINAL_RESULT::STUCKING;
      r.active=false;
      r.looked_back=r.turning=true;
      const int side=r.preferred_turn ? r.preferred_turn : 1;
      bool found=false;
      auto test_turn=footprint;
      Eigen::Vector2i hit(-1,-1);
      test_turn.risk=[&](const Eigen::Vector2i& cell) {
        if (!map->bodyRisk(cell)) return false;
        hit=cell;
        return true;
      };
      for (int degrees : {150,90,60,30}) {
        for (int sign : {side,-side}) {
          r.heading=std::remainder(fd_->odom_yaw_+sign*degrees*M_PI/180.,2.*M_PI);
          if (!body_planning_ || test_turn.pivot(base,fd_->odom_yaw_,r.heading)) {
            found=true;
            break;
          }
          RCLCPP_INFO(node_->get_logger(),"Pivot precheck rejected %+d deg at grid index (%d,%d), occupancy=%d",
                      sign*degrees,hit.x(),hit.y(),map->getOccupancy(hit));
        }
        if (found) break;
      }
      if (!found) {
        RCLCPP_WARN(node_->get_logger(),"No feasible frontier or pivot at (%.3f, %.3f), no retreat from planner precheck",
                    base.x(),base.y());
        return FINAL_RESULT::STUCKING;
      }
      r.goal=base;
    } else {
      const Vector2d delta=path[1]-base;
      r.heading=std::atan2(delta.y(),delta.x());
      r.turning=std::abs(std::remainder(r.heading-fd_->odom_yaw_,2*M_PI))>.35;
    }
    r.needs_turn=false;
    r.preferred_turn=0;
    ed->next_best_path_=std::move(path);
  }
  ed->selected_object_id_=-1;
  ed->next_pos_=r.goal;
  selected_mode_=EXPL_RESULT::EXPLORATION;
  continuous_face_=r.turning;
  continuous_heading_=r.heading;
  fd_->newest_action_=ACTION::MOVE_FORWARD;
  fallback_path_=true;
  return FINAL_RESULT::EXPLORE;
}

// Called only after normal semantic selection. A fallback path may still
// guide discovery, but neither its length nor its endpoint certifies arrival.
int ExplorationFSM::planMeasuredApproach(const Vector2d& base, double yaw)
{
  const auto& ed=expl_manager_->ed_;
  const auto& map=expl_manager_->sdf_map_;
  const int id=ed->selected_object_id_;
  const auto now=node_->get_clock()->now().nanoseconds();
  const auto wait=[&]() {
    approach_.reset();
    approach_wait_=true;
    const auto t=std::chrono::steady_clock::now();
    if (!wait_since_.time_since_epoch().count()) wait_since_=t;
    if (t-wait_since_ >= 8s) {
      RCLCPP_WARN(node_->get_logger(),"No fresh target or reachable stand-off for id=%d",id+1);
      return FINAL_RESULT::STUCKING;
    }
    return FINAL_RESULT::SEARCH_OBJECT;
  };
  if (id>=0 && expl_manager_->object_map2d_->reviewState(id)==ObjectMap2D::REJECTED)
    return wait();
  Vector2d target;
  const bool fresh=id>=0 && map->measuredTarget(id,now,target,true);
  const bool tracked=fresh || (id>=0 && map->measuredTarget(id,now,target,false));
  if (!tracked || (target-base).norm()>2.6) {
    if (ed->next_best_path_.size()<2 || (ed->next_best_path_.back()-base).norm()<.20)
      return wait();
    fd_->newest_action_=ACTION::MOVE_FORWARD;
    return FINAL_RESULT::SEARCH_OBJECT;
  }
  const physical_approach::Range range(base,yaw,target);
  const auto free=[&](const Eigen::Vector2i& c) {
    return map->planningFree(c);
  };
  Eigen::Vector2i here;
  map->posToIndex(base,here);
  if (!free(here)) return wait();
  if (fresh && range.arrived()) {
    if (maybeReviewStop()) return FINAL_RESULT::SEARCH_OBJECT;
    RCLCPP_INFO(node_->get_logger(),"Measured arrival id=%d front_gap=%.3f heading_error=%.3f",
        id+1,range.gap,range.error);
    return FINAL_RESULT::REACH_OBJECT;
  }
  if (range.distance < physical_approach::front_offset+.40) return wait();
  if (range.distance <= physical_approach::radius+.06) {
    if (range.error<=.04) return wait();
    continuous_face_=true;
    continuous_heading_=range.bearing;
  } else {
    Vector2d origin,size;
    map->getRegion(origin,size);
    std::vector<Vector2d> path;
    if (frontier_approach_ && !active_view_.id) {
      const auto body=bodyRoute(map,base,unknown_pivot_);
      physical_approach::ObservationGoal view{target,body};
      SweptSearch search{body};
      auto& r=recovery_;
      const bool same=observation_target_==id;
      if (same && frontier_progress_.active && continuous_route_.reason=="measured_approach") {
        const auto& held=frontier_progress_.path;
        if (!r.needs_turn && !r.excluded(held.back()) && view.usable(held))
          path=held;
        else frontier_progress_.reset();
      }
      if (path.empty() && !r.pending.empty()) {
        if (same) {
          path=r.retryPath(search,base,yaw);
          if (!view.usable(path)) path.clear();
        } else r.pending.clear();
      }
      if (path.empty()) {
        path=view.plan(r,search,base,yaw,inflationQuery(map),
            [&](const Eigen::Vector2i& c){return map->visitedOnly(c);});
        if (path.empty()) {
          // A blocked viewing site is not an arrival. Try a nearer reachable
          // frontier to observe again, subject to the ordinary recovery budget.
          r.active=r.turning=false;
          frontier_progress_.reset();
          return FINAL_RESULT::NO_FRONTIER;
        }
        RCLCPP_INFO(node_->get_logger(),"Observation route id=%d view=(%.3f,%.3f) target=(%.3f,%.3f) range=%.3f",
            id+1,path.back().x(),path.back().y(),target.x(),target.y(),(path.back()-target).norm());
      }
      r.active=r.turning=r.needs_turn=false;
      r.preferred_turn=0;
    } else {
      path=physical_approach::route(base,target,origin,map->getResolution(),free,inflationQuery(map));
    }
    if (path.empty()) return wait();
    ed->next_pos_=path.back();
    ed->next_best_path_=std::move(path);
  }
  terminal_route_=true;
  fd_->newest_action_=ACTION::MOVE_FORWARD;
  return FINAL_RESULT::SEARCH_OBJECT;
}

/**
 * @brief Plan the next action based on current state and environment
 * @return Final result indicating the planned action type and exploration state
 *
 * This is the core planning function that decides what action the robot should take next.
 * It handles obstacle avoidance, frontier exploration, object search, and stuck recovery.
 */
int ExplorationFSM::callActionPlanner(bool* kept_frontier)
{
  const double stucking_distance = FSMConstants::STUCKING_DISTANCE;
  const double reach_distance = FSMConstants::REACH_DISTANCE;
  const double soft_reach_distance = FSMConstants::SOFT_REACH_DISTANCE;

  bool frontier_change_flag = updateFrontierAndObject();

  int expl_res, final_res;
  Eigen::Vector2d current_pos = Eigen::Vector2d(fd_->start_pt_(0), fd_->start_pt_(1));
  Eigen::Vector2d last_pos = Eigen::Vector2d(fd_->last_start_pos_(0), fd_->last_start_pos_(1));
  double current_yaw = fd_->start_yaw_(0);
  fd_->last_start_pos_ = fd_->start_pt_;

  // Inspection is a bounded detour, never a REACH_OBJECT/STOP condition.
  // With no request the original planner takes exactly the baseline path.
  if (active_view_.id) return planInspection();

  // Compare before arrival testing so a newly selected object cannot inherit
  // the old goal's STOP. No extra Habitat motion is consumed by the handshake.
  if (maybeCompareCandidates()) return FINAL_RESULT::EXPLORE;

  // Recompute the no-frontier pool before arrival checks as well: a changed
  // completed review must not inherit the old provisional goal's STOP.
  if (review_choice_no_frontier_ && expl_manager_->no_frontier_choice_active_) {
    const int previous_id=expl_manager_->ed_->selected_object_id_;
    const int new_mode=expl_manager_->planNextBestPoint(fd_->start_pt_,fd_->start_yaw_(0));
    if (new_mode==EXPL_RESULT::EXPLORATION || expl_manager_->ed_->selected_object_id_!=previous_id)
      fd_->final_result_=FINAL_RESULT::EXPLORE;
    if (expl_manager_->no_frontier_choice_active_ && maybeCompareCandidates(true))
      return FINAL_RESULT::EXPLORE;
  }

  // Reach the object - check if close enough to target object
  if (!measured_approach_ && fd_->final_result_ == FINAL_RESULT::SEARCH_OBJECT &&
      (current_pos - expl_manager_->ed_->next_pos_).norm() < reach_distance) {
    if (maybeReviewStop()) return FINAL_RESULT::SEARCH_OBJECT;
    RCLCPP_ERROR(node_->get_logger(), "Reach the object successfully!!!");
    final_res = FINAL_RESULT::REACH_OBJECT;
    return final_res;
  }

  /*******  Escape-from-stuck logic START *******/
  // Detect if robot is stuck and initiate escape sequence
  int last_action = fd_->newest_action_;
  if (!continuous_ && !fd_->escape_stucking_flag_ && (current_pos - last_pos).norm() < stucking_distance &&
      last_action == ACTION::MOVE_FORWARD) {
    if (fd_->final_result_ == FINAL_RESULT::SEARCH_OBJECT &&
        (current_pos - expl_manager_->ed_->next_pos_).norm() < soft_reach_distance) {
      if (maybeReviewStop()) return FINAL_RESULT::SEARCH_OBJECT;
      RCLCPP_ERROR(node_->get_logger(), "Reach the object successfully!!!");
      final_res = FINAL_RESULT::REACH_OBJECT;
      return final_res;
    }

    bool past_stucking_flag = false;
    for (auto stucking_point : fd_->stucking_points_) {
      Vector2d stucking_pos = Vector2d(stucking_point(0), stucking_point(1));
      double stucking_yaw = stucking_point(2);
      if ((stucking_pos - current_pos).norm() < stucking_distance &&
          fabs(stucking_yaw - current_yaw) < FSMConstants::ACTION_ANGLE) {
        past_stucking_flag = true;
        RCLCPP_ERROR(node_->get_logger(), "Still stuck at the same place");
        break;
      }
    }
    if (!past_stucking_flag) {
      fd_->escape_stucking_flag_ = true;
      fd_->escape_stucking_count_ = 0;
      fd_->escape_stucking_pos_ = current_pos;
      fd_->escape_stucking_yaw_ = current_yaw;
    }
  }

  if (fd_->escape_stucking_flag_ && (current_pos - last_pos).norm() >= stucking_distance) {
    RCLCPP_ERROR(node_->get_logger(), "Escaped from stuck state.");
    fd_->escape_stucking_flag_ = false;
  }

  if (fd_->escape_stucking_flag_) {
    RCLCPP_ERROR(node_->get_logger(), "Escaping stuck...");
    if (fd_->escape_stucking_count_ == 0)
      fd_->newest_action_ = ACTION::TURN_RIGHT;
    else if (fd_->escape_stucking_count_ == 1)
      fd_->newest_action_ = ACTION::MOVE_FORWARD;
    else if (fd_->escape_stucking_count_ == 2)
      fd_->newest_action_ = ACTION::TURN_RIGHT;
    else if (fd_->escape_stucking_count_ == 3)
      fd_->newest_action_ = ACTION::MOVE_FORWARD;
    else if (fd_->escape_stucking_count_ == 4)
      fd_->newest_action_ = ACTION::TURN_LEFT;
    else if (fd_->escape_stucking_count_ == 5)
      fd_->newest_action_ = ACTION::TURN_LEFT;
    else if (fd_->escape_stucking_count_ == 6)
      fd_->newest_action_ = ACTION::TURN_LEFT;
    else if (fd_->escape_stucking_count_ == 7)
      fd_->newest_action_ = ACTION::MOVE_FORWARD;
    else if (fd_->escape_stucking_count_ == 8)
      fd_->newest_action_ = ACTION::TURN_LEFT;
    else if (fd_->escape_stucking_count_ == 9)
      fd_->newest_action_ = ACTION::MOVE_FORWARD;
    else {
      // Failed to escape - mark area as occupied and add to stuck points
      RCLCPP_ERROR(node_->get_logger(), "Cannot escape stuck state.");
      fd_->escape_stucking_flag_ = false;
      expl_manager_->sdf_map_->setForceOccGrid(current_pos);
      double forward_distance = FSMConstants::FORWARD_DISTANCE;
      Eigen::Vector2d forward_pos = fd_->escape_stucking_pos_;
      forward_pos(0) += forward_distance * cos(fd_->escape_stucking_yaw_);
      forward_pos(1) += forward_distance * sin(fd_->escape_stucking_yaw_);
      expl_manager_->sdf_map_->setForceOccGrid(forward_pos);
      forward_distance = FSMConstants::FORWARD_DISTANCE * 2.0;
      forward_pos = fd_->escape_stucking_pos_;
      forward_pos(0) += forward_distance * cos(fd_->escape_stucking_yaw_);
      forward_pos(1) += forward_distance * sin(fd_->escape_stucking_yaw_);
      expl_manager_->sdf_map_->setForceOccGrid(forward_pos);
      fd_->dormant_frontier_flag_ = true;
      Vector3d stucking_point(
          fd_->escape_stucking_pos_(0), fd_->escape_stucking_pos_(1), fd_->escape_stucking_yaw_);
      fd_->stucking_points_.push_back(stucking_point);
    }

    if (fd_->escape_stucking_flag_) {
      fd_->escape_stucking_count_++;
      return fd_->final_result_;
    }
  }

  /*******  Decide whether to replan path (stability heuristic) START *******/
  // Use path stability to reduce oscillation between different frontier targets
  vector<Vector2d> last_next_best_path = expl_manager_->ed_->next_best_path_;
  Vector2d last_next_pos = expl_manager_->ed_->next_pos_;
  if (fd_->dormant_frontier_flag_) {
    fd_->replan_flag_ = true;
    fd_->dormant_frontier_flag_ = false;
  }
  else if (frontier_progress_s_==0. && approach_.target < 0 && fd_->final_result_ == FINAL_RESULT::EXPLORE &&
           !frontier_change_flag && !review_replan_)
    fd_->replan_flag_ = false;

  const bool retain=kept_frontier && frontier_progress_.active && !review_replan_ &&
      !active_view_.id && !expl_manager_->no_frontier_choice_active_;
  expl_res = expl_manager_->planNextBestPoint(fd_->start_pt_, fd_->start_yaw_(0),retain);
  if (retain && expl_res==EXPL_RESULT::EXPLORATION) {
    expl_manager_->ed_->next_best_path_=std::move(last_next_best_path);
    expl_manager_->ed_->next_pos_=last_next_pos;
    *kept_frontier=true;
    return FINAL_RESULT::EXPLORE;
  }

  if (review_choice_no_frontier_ && expl_manager_->no_frontier_choice_active_) {
    if (maybeCompareCandidates(true)) return FINAL_RESULT::EXPLORE;
    if (expl_manager_->ed_->selected_object_id_ != expl_manager_->no_frontier_preferred_)
      expl_res=expl_manager_->planNextBestPoint(fd_->start_pt_,fd_->start_yaw_(0));
  }
  if (expl_res != EXPL_RESULT::EXPLORATION) {
    fd_->replan_flag_ = true;
  }
  if (expl_res == EXPL_RESULT::EXPLORATION && !fd_->replan_flag_) {
    expl_manager_->ed_->next_best_path_ = last_next_best_path;
    expl_manager_->ed_->next_pos_ = last_next_pos;
    fd_->replan_flag_ = true;
  }
  review_replan_ = false;
  selected_mode_ = expl_res;
  /*******  Decide whether to replan path (stability heuristic) END *******/

  // Publish exploration result to monitor
  std_msgs::msg::Int32 expl_result_msg;
  expl_result_msg.data = expl_res;
  expl_result_pub_->publish(expl_result_msg);

  // Determine current high-level state based on exploration results
  if (expl_res == EXPL_RESULT::EXPLORATION)
    final_res = FINAL_RESULT::EXPLORE;
  else if (expl_res == EXPL_RESULT::NO_COVERABLE_FRONTIER ||
           expl_res == EXPL_RESULT::NO_PASSABLE_FRONTIER)
    final_res = FINAL_RESULT::NO_FRONTIER;
  else
    final_res = FINAL_RESULT::SEARCH_OBJECT;

  if (measured_approach_ && final_res == FINAL_RESULT::SEARCH_OBJECT) {
    if (review_enabled_ && maybeReviewSelected(expl_res)) return FINAL_RESULT::SEARCH_OBJECT;
    return planMeasuredApproach(current_pos,current_yaw);
  }
  if (final_res == FINAL_RESULT::NO_FRONTIER || expl_manager_->ed_->next_best_path_.empty()) {
    RCLCPP_WARN(node_->get_logger(), "No (passable) frontier");
    return final_res;
  }

  if (review_enabled_ && maybeReviewSelected(expl_res)) {
    return FINAL_RESULT::SEARCH_OBJECT;
  }

  Eigen::Vector2d end_pos = expl_manager_->ed_->next_pos_;
  Eigen::Vector2d last_end_pos = fd_->last_next_pos_;
  fd_->last_next_pos_ = end_pos;
  double min_dist = (current_pos - end_pos).norm();
  RCLCPP_WARN(node_->get_logger(), "To the next point (%.2fm %.2fm), distance = %.2f m",
      end_pos(0), end_pos(1), min_dist);

  // Handling being stuck while exploring toward a specific frontier
  if (final_res == FINAL_RESULT::EXPLORE) {
    // Force dormant if very close to target but still exploring
    if (min_dist < FSMConstants::FORCE_DORMANT_DISTANCE) {
      RCLCPP_ERROR(node_->get_logger(), "Force set dormant frontier.");
      expl_manager_->frontier_map2d_->setForceDormantFrontier(end_pos);
      fd_->dormant_frontier_flag_ = true;
    }

    // Count consecutive times with same target position while stuck
    if (!continuous_ && (end_pos - last_end_pos).norm() < 1e-3 &&
        (current_pos - last_pos).norm() < stucking_distance) {
      fd_->stucking_next_pos_count_++;
      if (fd_->stucking_next_pos_count_ > 8) {
        RCLCPP_ERROR(node_->get_logger(), "stucking_next_pos_count_ = %d",
            fd_->stucking_next_pos_count_);
      }
    }
    else
      fd_->stucking_next_pos_count_ = 0;

    // Mark frontier as dormant if stuck too long with same target
    if (fd_->stucking_next_pos_count_ >= FSMConstants::MAX_STUCKING_NEXT_POS_COUNT) {
      RCLCPP_ERROR(node_->get_logger(), "Set dormant frontier.");
      fd_->stucking_action_count_ = 0;
      fd_->stucking_next_pos_count_ = 0;
      expl_manager_->frontier_map2d_->setForceDormantFrontier(end_pos);
      fd_->dormant_frontier_flag_ = true;
    }
  }

  // Track consecutive stuck actions globally
  if (!continuous_ && (current_pos - last_pos).norm() < stucking_distance) {
    fd_->stucking_action_count_++;
    if (fd_->stucking_action_count_ > 15) {
      RCLCPP_ERROR(node_->get_logger(), "Stucking action count = %d",
          fd_->stucking_action_count_);
    }
  }
  else
    fd_->stucking_action_count_ = 0;

  // If stuck for too long globally, terminate episode
  if (fd_->stucking_action_count_ >= FSMConstants::MAX_STUCKING_COUNT) {
    RCLCPP_ERROR(node_->get_logger(), "Stuck for too long, stopping episode.");
    final_res = FINAL_RESULT::STUCKING;
    return final_res;
  }

  // Plan specific action based on exploration result
  if (expl_res == EXPL_RESULT::SEARCH_EXTREME)
    fd_->newest_action_ =
        planNextBestAction(current_pos, current_yaw, expl_manager_->ed_->next_best_path_, false);
  else
    fd_->newest_action_ =
        planNextBestAction(current_pos, current_yaw, expl_manager_->ed_->next_best_path_);

  return final_res;
}

bool ExplorationFSM::maybeReviewSelected(int exploration_result)
{
  if (review_automatic_) return false;
  const int id = expl_manager_->ed_->selected_object_id_;
  vector<double> data;
  auto& objects = expl_manager_->object_map2d_;
  if (!objects->reviewInfo(id, data)) {
    if (exploration_result != EXPL_RESULT::EXPLORATION)
      RCLCPP_INFO(node_->get_logger(),
          "[Review bypass] episode=%d reason=missing_object_metadata selection=%d step=%d",
          review_episode_, exploration_result, review_step_);
    return false;
  }
  // High-confidence selection retains the complete original path.
  if (data[1] >= data[2]) return false;
  const int status = objects->reviewState(id);
  const bool inconclusive = status == ObjectMap2D::UNCERTAIN ||
      status == ObjectMap2D::PENDING_EVIDENCE;
  if (inconclusive && review_fallback_logged_.insert(id).second) {
    RCLCPP_INFO(node_->get_logger(), "[Review fallback] episode=%d id=%d reason=%s step=%d",
        review_episode_, id + 1,
        review_step_ >= review_late_step_ ? "step_budget" : "no_passable_frontier", review_step_);
  }
  if (status != ObjectMap2D::UNREVIEWED &&
      !(review_lineage_ && inconclusive && evidence_revisions_[id] > reviewed_revisions_[id]))
    return false;
  reviewed_revisions_[id] = evidence_revisions_[id];
  return requestReview(id, exploration_result, data, false);
}

bool ExplorationFSM::maybeReviewStop()
{
  if (!review_stop_) return false;
  const int id = expl_manager_->ed_->selected_object_id_;
  vector<double> info;
  if (!expl_manager_->object_map2d_->reviewInfo(id, info)) {
    RCLCPP_INFO(node_->get_logger(), "[Stop review bypass] reason=missing_object_metadata step=%d", review_step_);
    return false;
  }
  // One bounded STOP review per candidate; inconclusive results retain the
  // original late/no-frontier fallback. Do not create a zero-step retry loop.
  if (stop_reviewed_.count(id)) return false;
  const bool fresh = evidence_observation_ > 0 &&
      evidence_observation_ + 2 >= static_cast<uint32_t>(review_step_);
  const bool conflict = fresh && conflicting_evidence_.count(id);
  if (fresh && reliable_evidence_.count(id) && !conflict) {
    RCLCPP_INFO(node_->get_logger(), "[Stop review bypass] id=%d reason=current_linked_evidence step=%d", id + 1, review_step_);
    return false;
  }
  stop_reviewed_.insert(id);
  RCLCPP_INFO(node_->get_logger(), "[Stop review trigger] id=%d reason=%s step=%d", id + 1,
      conflict ? "category_conflict" : "missing_current_evidence", review_step_);
  return requestReview(id, selected_mode_, info, true);
}

bool ExplorationFSM::maybeCompareCandidates(bool no_frontier)
{
  if (!review_choice_ || review_pending_id_ >= 0 || active_view_.id) return false;
  if (comparison_pending_) throw std::runtime_error("Comparison handshake still pending");
  auto map = expl_manager_->object_map2d_;
  const bool late = !physical_review_ && review_step_ >= 400;
  vector<ChoiceCandidate> candidates;
  for (int id : comparison_candidates_) {
    const int status = map->reviewState(id);
    Vector2d goal; vector<Vector2d> path;
    candidates.push_back({id, status == ObjectMap2D::CONFIRMED, status == ObjectMap2D::REJECTED,
        status != ObjectMap2D::REJECTED && expl_manager_->candidatePath(fd_->start_pt_, id, goal, path)});
  }
  auto ids = no_frontier ? expl_manager_->no_frontier_pool_ : comparisonPool(physical_review_ ? 0 : review_step_, candidates);
  int& preferred=no_frontier ? expl_manager_->no_frontier_preferred_ : map->comparison_preferred_;
  if (no_frontier && ids.size()==1) {
    if (expl_manager_->ed_->selected_object_id_ != ids[0]) fd_->final_result_=FINAL_RESULT::EXPLORE;
    preferred=ids[0];
    RCLCPP_INFO(node_->get_logger(),"[No-frontier single candidate] id=%d step=%d",ids[0]+1,review_step_);
    return false;
  }
  if (ids.empty()) {
    preferred = -1;
    return false;
  }
  const string phase=no_frontier ? "no_frontier" : (late ? "late_unconfirmed" : "multiple_confirmed");
  string key = phase;
  for (int id : ids) key += ":" + std::to_string(id) + "/" + std::to_string(comparison_revisions_[id]);
  auto cached = comparison_cache_.find(key);
  if (cached != comparison_cache_.end()) {
    if (expl_manager_->ed_->selected_object_id_ != cached->second) fd_->final_result_ = FINAL_RESULT::EXPLORE;
    preferred = cached->second;
    return false;
  }
  preferred = -1;
  comparison_key_ = key;
  comparison_message_ = plan_env::msg::CandidateComparison();
  comparison_message_.episode_token = map->evidence_episode_token_;
  comparison_message_.observation_id = review_step_;
  comparison_message_.request_id = ++comparison_request_;
  comparison_message_.reason=phase;
  for (int id : ids) comparison_message_.candidate_ids.push_back(id + 1);
  comparison_pending_ = true;
  comparison_resume_action_ = fd_->newest_action_;
  fd_->newest_action_ = ACTION::COMPARE_CANDIDATES;
  RCLCPP_INFO(node_->get_logger(), "[Comparison request] request=%u candidates=%zu phase=%s step=%d",
      comparison_request_, ids.size(), phase.c_str(), review_step_);
  string exact_ids;
  for (int id:ids) exact_ids+=(exact_ids.empty()?"":",")+std::to_string(id+1);
  RCLCPP_INFO(node_->get_logger(),"[Comparison pool] request=%u ids=%s phase=%s step=%d",
      comparison_request_,exact_ids.c_str(),phase.c_str(),review_step_);
  comparison_pub_->publish(comparison_message_);
  return true;
}

bool ExplorationFSM::maybeReviewAutomatic()
{
  if (!review_automatic_ || review_pending_id_ >= 0 || active_view_.id) return false;
  auto& objects = expl_manager_->object_map2d_;
  // Python publishes only threshold-qualified, novel, budget-eligible frames.
  // Sort IDs so callback/unordered-map iteration cannot affect scheduling.
  std::set<int> candidates;
  for (const auto& entry : evidence_revisions_) candidates.insert(entry.first);
  for (int id : candidates) {
    const int status = objects->reviewState(id);
    if (status == ObjectMap2D::CONFIRMED || status == ObjectMap2D::REJECTED) continue;
    if (reviewed_revisions_.count(id) && evidence_revisions_.at(id) <= reviewed_revisions_.at(id)) continue;
    vector<double> data;
    if (!objects->reviewInfo(id, data)) continue;
    if (review_fused_ && !objects->reviewEligible(id)) continue;
    reviewed_revisions_[id] = evidence_revisions_.at(id);
    RCLCPP_INFO(node_->get_logger(), "[Automatic review trigger] id=%d evidence_step=%u step=%d",
        id + 1, evidence_revisions_.at(id), review_step_);
    return requestReview(id, selected_mode_, data, false, true);
  }
  if (review_fused_ && !inspection_candidates_.empty() && !(review_annular_ && !physical_review_ && review_step_ >= 400)) {
    const int alternative = expl_manager_->reachableConfirmedTarget(fd_->odom_pos_);
    if (alternative >= 0) {
      if (inspection_suppressed_at_ != review_step_) {
        RCLCPP_INFO(node_->get_logger(), "[Inspection deferred] confirmed_id=%d pending=%zu step=%d",
            alternative + 1, inspection_candidates_.size(), review_step_);
        inspection_suppressed_at_ = review_step_;
      }
      return false;
    }
    for (int id : inspection_candidates_) {
      vector<double> data;
      if (objects->reviewState(id) != ObjectMap2D::UNCERTAIN ||
          !objects->reviewEligible(id, false) || !objects->reviewInfo(id, data)) continue;
      RCLCPP_INFO(node_->get_logger(), "[Conditional inspection trigger] id=%d step=%d", id + 1, review_step_);
      return requestReview(id, selected_mode_, data, false, true, true);
    }
  }
  return false;
}

bool ExplorationFSM::requestReview(int id, int exploration_result, const vector<double>& data,
    bool at_stop, bool automatic, bool inspection)
{
  review_pending_id_ = id;
  review_pending_selection_ = exploration_result;
  review_pending_high_confidence_stop_ = at_stop && data[1] >= data[2];
  review_pending_automatic_ = automatic;
  review_pending_inspection_ = inspection;
  review_resume_action_ = fd_->newest_action_;
  if (!automatic) {
    review_resume_pos_ = expl_manager_->ed_->next_pos_;
    review_resume_path_ = expl_manager_->ed_->next_best_path_;
  }
  std_msgs::msg::Float64MultiArray target;
  target.data = data;
  if (at_stop) target.data.push_back(1.0);
  if (automatic) target.data.push_back(review_fused_ ? (inspection ? 4.0 : 3.0) : 2.0);
  review_target_pub_->publish(target);
  fd_->newest_action_ = ACTION::REVIEW_TARGET;
  RCLCPP_INFO(node_->get_logger(),
      "[Review selected] episode=%d id=%d confidence=%.4f threshold=%.4f step=%d",
      review_episode_, id + 1, data[1], data[2], review_step_);
  return true;
}

int ExplorationFSM::planInspection()
{
  const Vector2d position(fd_->start_pt_(0), fd_->start_pt_(1));
  if (active_view_.turn_first && !active_view_.oriented) {
    const auto direction = (active_view_.center - position).eval();
    double difference = std::atan2(direction.y(), direction.x()) - fd_->start_yaw_(0);
    wrapAngle(difference);
    if (direction.norm() > 0.05 && std::abs(difference) > 18.0 * M_PI / 180.0 &&
        active_view_.orientation_steps < 6) {
      if (continuous_) {
        continuous_face_ = true;
        continuous_heading_ = std::atan2(direction.y(), direction.x());
        fd_->newest_action_ = ACTION::TURN_LEFT;
        return FINAL_RESULT::EXPLORE;
      }
      ++active_view_.orientation_steps;
      fd_->newest_action_ = difference > 0 ? ACTION::TURN_LEFT : ACTION::TURN_RIGHT;
      return FINAL_RESULT::EXPLORE;
    }
    // Each real turn already supplied a fresh frame to the Python reviewer.
    // If still uncertain, continue the existing size-adaptive safe route.
    active_view_.oriented = true;
  }
  auto map = expl_manager_->sdf_map_;
  auto clear = [map](const Vector2d& p) {
    return map->isInMap(p) && map->getOccupancy(p) != SDFMap2D::UNKNOWN &&
        map->getOccupancy(p) != SDFMap2D::OCCUPIED;
  };
  auto safe = [map, clear](const Vector2d& p) {
    return clear(p) && (map->softInflation() || map->getInflateOccupancy(p) != 1);
  };
  auto route = [this, position](const Vector2d& goal, vector<Vector2d>& path) {
    auto& astar = expl_manager_->path_finder_;
    astar->reset();
    if (astar->astarSearch(position, goal, 0.10, 0.05, Astar2D::SAFETY_MODE::NORMAL) !=
        Astar2D::REACH_END) return false;
    path = astar->getPath();
    return true;
  };
  vector<Vector2d> path;
  const bool was_locked = active_view_.locked;
  const bool planned = active_view_.plan(position, safe, clear, route, path);
  if (!was_locked && active_view_.annular) {
    const auto& s=active_view_.search;
    RCLCPP_INFO(node_->get_logger(),
        "[Annular search] id=%d mode=%s step=%d radius=%.6f generated=%d safe=%d visible=%d access=%d arcs=%d accepted=%d",
        active_view_.id, active_view_.crop_pose ? "crop_pose" : "framing", review_step_,
        active_view_.radius,s.generated,s.safe,s.visible,s.access,s.arcs,static_cast<int>(planned));
  }
  if (!planned) {
    fd_->newest_action_ = !was_locked && active_view_.annular ?
        ACTION::INSPECTION_NO_ROUTE : ACTION::INSPECTION_FAILED;
    return FINAL_RESULT::EXPLORE;
  }
  if (!was_locked)
    RCLCPP_INFO(node_->get_logger(), "[Active view] id=%d point=(%.3f, %.3f) radius=%.3f",
        active_view_.id, active_view_.goal.x(), active_view_.goal.y(), active_view_.radius);
  if (!was_locked && active_view_.framing)
    RCLCPP_INFO(node_->get_logger(), "[Framed view] id=%d minimum=%.6f selected_radius=%.6f",
        active_view_.id, active_view_.minimum_radius,
        (active_view_.goal - active_view_.center).norm());
  expl_manager_->ed_->next_pos_ = active_view_.goal;
  expl_manager_->ed_->next_best_path_ = path;
  if ((position - active_view_.goal).norm() <= (active_view_.annular ? .20 : .3125) && active_view_.framed(position)) {
    if (!active_view_.visible(position, clear)) {
      fd_->newest_action_ = ACTION::INSPECTION_FAILED;
      return FINAL_RESULT::EXPLORE;
    }
    double yaw = std::atan2(active_view_.center.y() - position.y(),
                           active_view_.center.x() - position.x());
    double difference = yaw - fd_->start_yaw_(0);
    wrapAngle(difference);
    if (std::abs(difference) <= 18.0 * M_PI / 180.0) {
      if (continuous_ && active_view_.annular && !continuous_sample_pending_) {
        continuous_sample_pending_ = true;
        fd_->newest_action_ = ACTION::OBSERVE;
        return FINAL_RESULT::EXPLORE;
      }
      continuous_sample_pending_ = false;
      if (active_view_.annular) {
        RCLCPP_INFO(node_->get_logger(), "[Annular sample] id=%d sample=%zu/%zu step=%d position=(%.4f,%.4f) yaw=%.4f",
            active_view_.id,active_view_.sample_index+1,active_view_.samples.size(),review_step_,
            position.x(),position.y(),fd_->start_yaw_(0));
        if (active_view_.advanceSample()) return planInspection();
      }
      fd_->newest_action_ = ACTION::INSPECT;
    } else {
      if (continuous_) { continuous_face_ = true; continuous_heading_ = yaw; }
      fd_->newest_action_ = difference > 0 ? ACTION::TURN_LEFT : ACTION::TURN_RIGHT;
    }
  } else {
    fd_->newest_action_ = planNextBestAction(position, fd_->start_yaw_(0), path);
    // Quantized execution follows the current heading, which can differ
    // from the continuous path direction by half a turn increment.
    if (!continuous_ && fd_->newest_action_ == ACTION::MOVE_FORWARD) {
      Vector2d end = position + 0.25 * Vector2d(
          std::cos(fd_->start_yaw_(0)), std::sin(fd_->start_yaw_(0)));
      auto motion_safe = [&](const Vector2d& p) {
        return safe(p) && (!active_view_.annular || !active_view_.sample_index || active_view_.framed(p));
      };
      if (!ActiveView::safePath({position, end}, motion_safe))
        fd_->newest_action_ = ACTION::INSPECTION_FAILED;
    }
  }
  return FINAL_RESULT::EXPLORE;
}

int ExplorationFSM::planNextBestAction(
    Vector2d current_pos, double current_yaw, const vector<Vector2d>& path, bool need_safety)
{
  if (continuous_) return ACTION::MOVE_FORWARD;  // Follow the full safe A* polyline.
  const double local_distance = FSMConstants::LOCAL_DISTANCE;

  // Update target position based on path and local distance
  Vector2d local_pos = selectLocalTarget(current_pos, path, local_distance);
  fd_->local_pos_ = local_pos;

  // Compute the best step considering obstacles and safety
  Vector2d best_step;
  if ((current_pos - path.back()).norm() > FSMConstants::ACTION_DISTANCE && need_safety)
    best_step = computeBestStep(current_pos, current_yaw, local_pos);
  else
    best_step = local_pos;

  // Calculate target orientation from best step direction
  double target_yaw = std::atan2(best_step(1) - current_pos(1), best_step(0) - current_pos(0));
  return decideNextAction(current_yaw, target_yaw);
}

Vector2d ExplorationFSM::selectLocalTarget(
    const Vector2d& current_pos, const vector<Vector2d>& path, const double& local_distance)
{
  Vector2d target_pos = path.back();

  // Find the closest path point to current position as starting search index
  int start_path_id = 0;
  double min_dist = std::numeric_limits<double>::max();
  for (int i = 0; i < (int)path.size() - 1; i++) {
    Eigen::Vector2d pos = path[i];
    if ((pos - current_pos).norm() < min_dist) {
      min_dist = (pos - current_pos).norm();
      start_path_id = i + 1;
    }
  }

  // Select a local target position within the specified distance
  double len = (path[start_path_id] - current_pos).norm();
  for (int i = start_path_id + 1; i < (int)path.size(); i++) {
    len += (path[i] - path[i - 1]).norm();
    if (len > local_distance && (current_pos - path[i - 1]).norm() > 0.30) {
      target_pos = path[i - 1];
      break;
    }
  }

  return target_pos;
}

Vector2d ExplorationFSM::computeBestStep(
    const Vector2d& current_pos, double current_yaw, const Vector2d& target_pos)
{
  Vector2d best_step = target_pos;

  double min_cost = std::numeric_limits<double>::max();
  for (auto step : fp_->action_steps_) {
    double cost = computeActionTotalCost(current_pos, current_yaw, target_pos, step);
    if (cost < min_cost) {
      best_step = current_pos + step;
      min_cost = cost;
    }
  }

  return best_step;
}

// Compute total cost of taking a step towards target
// Considers distance-to-target, movement efficiency, and collision safety
double ExplorationFSM::computeActionTotalCost(const Vector2d& current_pos, double current_yaw,
    const Vector2d& target_pos, const Vector2d& step)
{
  const double traget_weight = FSMConstants::TARGET_WEIGHT;
  const double traget_close_weight1 = FSMConstants::TARGET_CLOSE_WEIGHT_1;
  const double traget_close_weight2 = FSMConstants::TARGET_CLOSE_WEIGHT_2;
  const double safety_weight = FSMConstants::SAFETY_WEIGHT;
  double cost = 0.0;

  // Distance-to-target cost
  Vector2d step_pos = current_pos + step;
  double target_cost = traget_weight * (step_pos - target_pos).norm();

  // Change-in-distance cost (negative if moving closer)
  double target_close_cost = (step_pos - target_pos).norm() - (current_pos - target_pos).norm();
  if (target_close_cost > 0)
    target_close_cost *= traget_close_weight1;
  else
    target_close_cost *= traget_close_weight2;

  // Safety distance cost
  double safety_cost = safety_weight * computeActionSafetyCost(current_pos, step);

  cost += target_cost + target_close_cost + safety_cost;
  return cost;
}

// Compute safety cost along the step using SDF distance to obstacles
// Returns higher cost for paths that go too close to obstacles
double ExplorationFSM::computeActionSafetyCost(const Vector2d& current_pos, const Vector2d& step)
{
  const double min_safe_distance = FSMConstants::MIN_SAFE_DISTANCE;
  const double sample_num = FSMConstants::SAMPLE_NUM;

  Vector2d dir = step;
  double len = dir.norm();
  dir.normalize();

  double safety_cost = 0.0;
  for (double l = len / sample_num; l < len; l += len / sample_num) {
    Vector2d ckpt = current_pos + l * dir;
    Vector2d grad;
    double dist_to_occ = expl_manager_->sdf_map_->getDistWithGrad(ckpt, grad);
    if (dist_to_occ < min_safe_distance)
      safety_cost += 1 / (dist_to_occ + 1e-2);
  }

  return safety_cost;
}

// Decide whether to turn or move forward based on yaw difference
// Uses action angle threshold to determine if orientation adjustment is needed
int ExplorationFSM::decideNextAction(double current_yaw, double target_yaw)
{
  wrapAngle(target_yaw);
  wrapAngle(current_yaw);
  double yaw_diff = target_yaw - current_yaw;
  wrapAngle(yaw_diff);

  int next_action;
  if (std::fabs(yaw_diff) > FSMConstants::ACTION_ANGLE / 1.9) {
    if (yaw_diff > 0)
      next_action = ACTION::TURN_LEFT;
    else
      next_action = ACTION::TURN_RIGHT;
  }
  else
    next_action = ACTION::MOVE_FORWARD;

  return next_action;
}

void ExplorationFSM::visualize()
{
  auto ed_ptr = expl_manager_->ed_;

  // Lambda function to convert 2D vectors to 3D for visualization
  auto vec2dTo3d = [](const vector<Eigen::Vector2d>& vec2d, double z = 0.15) {
    vector<Eigen::Vector3d> vec3d;
    for (auto v : vec2d) vec3d.push_back(Vector3d(v(0), v(1), z));
    return vec3d;
  };

  // Draw frontier
  static int last_ftr2d_num = 0;
  for (int i = 0; i < (int)ed_ptr->frontiers_.size(); ++i) {
    visualization_->drawCubes(vec2dTo3d(ed_ptr->frontiers_[i]), fp_->vis_scale_,
        visualization_->getColor(double(i) / ed_ptr->frontiers_.size(), 1.0), "frontier", i, 4);
  }
  for (int i = ed_ptr->frontiers_.size(); i < last_ftr2d_num; ++i) {
    visualization_->drawCubes({}, fp_->vis_scale_, Vector4d(0, 0, 0, 1), "frontier", i, 4);
  }
  last_ftr2d_num = ed_ptr->frontiers_.size();

  // Draw dormant frontier
  static int last_dftr2d_num = 0;
  for (int i = 0; i < (int)ed_ptr->dormant_frontiers_.size(); ++i) {
    visualization_->drawCubes(vec2dTo3d(ed_ptr->dormant_frontiers_[i]), fp_->vis_scale_,
        Vector4d(0, 0, 0, 1), "dormant_frontier", i, 4);
  }
  for (int i = ed_ptr->dormant_frontiers_.size(); i < last_dftr2d_num; ++i) {
    visualization_->drawCubes({}, fp_->vis_scale_, Vector4d(0, 0, 0, 1), "dormant_frontier", i, 4);
  }
  last_dftr2d_num = ed_ptr->dormant_frontiers_.size();

  // Draw object
  static int last_obj_num = 0;
  for (int i = 0; i < (int)ed_ptr->objects_.size(); ++i) {
    int label = ed_ptr->object_labels_[i];
    visualization_->drawCubes(vec2dTo3d(ed_ptr->objects_[i]), fp_->vis_scale_,
        visualization_->getColor(double(label) / 5.0, 1.0), "object", i, 4);
  }
  for (int i = ed_ptr->objects_.size(); i < last_obj_num; ++i) {
    visualization_->drawCubes({}, fp_->vis_scale_, Vector4d(0, 0, 0, 1), "object", i, 4);
  }
  last_obj_num = ed_ptr->objects_.size();

  // Draw next best path
  visualization_->drawLines(vec2dTo3d(ed_ptr->next_best_path_), fp_->vis_scale_,
      Vector4d(1, 0.2, 0.2, 1), "next_path", 1, 6);

  // Draw next local point
  vector<Vector2d> local_points;
  local_points.push_back(fd_->local_pos_);
  visualization_->drawSpheres(vec2dTo3d(local_points), fp_->vis_scale_ * 3,
      Vector4d(0.2, 0.2, 1.0, 1), "local_point", 1, 6);

  visualization_->drawLines(vec2dTo3d(ed_ptr->tsp_tour_), fp_->vis_scale_ / 1.25,
      Vector4d(0.2, 1, 0.2, 1), "tsp_tour", 0, 6);

  visualization_->drawSpheres(vec2dTo3d(fd_->traveled_path_), fp_->vis_scale_ * 1.5,
      Vector4d(2.0 / 255.0, 111.0 / 255.0, 197.0 / 255.0, 1), "traveled_path", 1, 6);
}

void ExplorationFSM::clearVisMarker()
{
  auto ed_ptr = expl_manager_->ed_;
  for (int i = 0; i < 500; ++i) {
    visualization_->drawCubes({}, fp_->vis_scale_, Vector4d(0, 0, 0, 1), "frontier", i, 4);
    visualization_->drawCubes({}, fp_->vis_scale_, Vector4d(0, 0, 0, 1), "dormant_frontier", i, 4);
    visualization_->drawCubes({}, fp_->vis_scale_, Vector4d(0, 0, 0, 1), "object", i, 4);
  }

  visualization_->drawLines({}, fp_->vis_scale_, Vector4d(0, 0, 1, 1), "next_path", 1, 6);
}

bool ExplorationFSM::updateFrontierAndObject()
{
  bool change_flag = false;
  auto frt_map = expl_manager_->frontier_map2d_;
  auto obj_map = expl_manager_->object_map2d_;
  auto ed = expl_manager_->ed_;
  Eigen::Vector2d start_pos2d = Eigen::Vector2d(fd_->start_pt_(0), fd_->start_pt_(1));

  change_flag = frt_map->isAnyFrontierChanged();
  frt_map->searchFrontiers();
  change_flag |= frt_map->dormantSeenFrontiers(start_pos2d, fd_->start_yaw_(0));
  frt_map->getFrontiers(ed->frontiers_, ed->frontier_averages_);
  frt_map->getDormantFrontiers(ed->dormant_frontiers_, ed->dormant_frontier_averages_);
  obj_map->getObjects(ed->objects_, ed->object_averages_, ed->object_labels_);

  return change_flag;
}

// Receive Habitat state messages
void ExplorationFSM::habitatStateCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
  if (!continuous_ && review_enabled_ && msg->data == HABITAT_STATE::ACTION_EXEC) {
    ++review_step_;  // Executed sensor/physics actions only, never review handshakes.
    expl_manager_->object_map2d_->setLateReviewEligibility(!physical_review_ && review_step_ >= review_late_step_);
  }
  if (msg->data == HABITAT_STATE::ACTION_FINISH && state_ == ROS_STATE::WAIT_ACTION_FINISH)
    transitState(PLAN_ACTION, "Habitat Finish Action");
  if (msg->data == HABITAT_STATE::EPISODE_FINISH)
    init(node_);
  return;
}

// Periodically update frontiers and visualize in idle states
void ExplorationFSM::frontierCallback()
{
  if (state_ != ROS_STATE::WAIT_TRIGGER && state_ != ROS_STATE::FINISH)
    return;

  updateFrontierAndObject();
  visualize();
}

// Receive user trigger to start exploration
void ExplorationFSM::triggerCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (state_ != ROS_STATE::WAIT_TRIGGER)
    return;
  fd_->trigger_ = true;
  std::cout << "Triggered!" << std::endl;
  transitState(PLAN_ACTION, "triggerCallback");
}

// Receive robot odometry and update traveled path + marker
void ExplorationFSM::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (continuous_) {
    const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    const auto age = node_->get_clock()->now().nanoseconds() - stamp;
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    if (msg->header.frame_id != "world" || msg->child_frame_id != "base_link" ||
        stamp <= continuous_odom_ns_ || age < 0 || age > odom_max_age_ns_ ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(q.z) ||
        !std::isfinite(q.w) || q.x != 0 || q.y != 0 || std::abs(q.z*q.z+q.w*q.w-1) > 1e-4) return;
    if (continuous_scan_started_) {
      double delta = 2*std::atan2(q.z,q.w)-fd_->odom_yaw_;
      wrapAngle(delta);
      continuous_scan_yaw_ += continuous_scan_direction_*delta;
    }
    continuous_odom_ns_ = stamp;
  }
  fd_->odom_pos_(0) = msg->pose.pose.position.x;
  fd_->odom_pos_(1) = msg->pose.pose.position.y;
  fd_->odom_pos_(2) = msg->pose.pose.position.z;

  fd_->odom_orient_.w() = msg->pose.pose.orientation.w;
  fd_->odom_orient_.x() = msg->pose.pose.orientation.x;
  fd_->odom_orient_.y() = msg->pose.pose.orientation.y;
  fd_->odom_orient_.z() = msg->pose.pose.orientation.z;

  Eigen::Vector3d rot_x = fd_->odom_orient_.toRotationMatrix().block<3, 1>(0, 0);
  fd_->odom_yaw_ = atan2(rot_x(1), rot_x(0));

  fd_->have_odom_ = true;

  Vector2d odom_pos2d = Vector2d(fd_->odom_pos_(0), fd_->odom_pos_(1));
  if (fd_->traveled_path_.empty())
    fd_->traveled_path_.push_back(odom_pos2d);
  else if ((fd_->traveled_path_.back() - odom_pos2d).norm() > 1e-2)
    fd_->traveled_path_.push_back(odom_pos2d);

  publishRobotMarker();
}

void ExplorationFSM::publishRobotMarker()
{
  const double robot_height = FSMConstants::ROBOT_HEIGHT;
  const double robot_radius = FSMConstants::ROBOT_RADIUS;

  // Create robot body cylinder marker
  visualization_msgs::msg::Marker robot_marker;
  robot_marker.header.frame_id = "world";
  robot_marker.header.stamp = node_->get_clock()->now();
  robot_marker.ns = "robot_position";
  robot_marker.id = 0;
  robot_marker.type = visualization_msgs::msg::Marker::CYLINDER;
  robot_marker.action = visualization_msgs::msg::Marker::ADD;

  // Set cylinder position
  robot_marker.pose.position.x = fd_->odom_pos_(0);
  robot_marker.pose.position.y = fd_->odom_pos_(1);
  robot_marker.pose.position.z = fd_->odom_pos_(2) + robot_height / 2.0;

  // Set cylinder orientation
  robot_marker.pose.orientation.x = fd_->odom_orient_.x();
  robot_marker.pose.orientation.y = fd_->odom_orient_.y();
  robot_marker.pose.orientation.z = fd_->odom_orient_.z();
  robot_marker.pose.orientation.w = fd_->odom_orient_.w();

  // Set cylinder dimensions
  robot_marker.scale.x = robot_radius * 2;  // Diameter
  robot_marker.scale.y = robot_radius * 2;  // Diameter
  robot_marker.scale.z = robot_height;      // Height

  // Set cylinder color (blue)
  robot_marker.color.r = 50.0 / 255.0;
  robot_marker.color.g = 50.0 / 255.0;
  robot_marker.color.b = 255.0 / 255.0;
  robot_marker.color.a = 1.0;

  // Create direction arrow marker
  visualization_msgs::msg::Marker arrow_marker;
  arrow_marker.header.frame_id = "world";
  arrow_marker.header.stamp = node_->get_clock()->now();
  arrow_marker.ns = "robot_direction";
  arrow_marker.id = 1;
  arrow_marker.type = visualization_msgs::msg::Marker::ARROW;
  arrow_marker.action = visualization_msgs::msg::Marker::ADD;

  // Set arrow position
  arrow_marker.pose.position.x = fd_->odom_pos_(0);
  arrow_marker.pose.position.y = fd_->odom_pos_(1);
  arrow_marker.pose.position.z = fd_->odom_pos_(2) + robot_height;

  // Set arrow orientation
  arrow_marker.pose.orientation.x = fd_->odom_orient_.x();
  arrow_marker.pose.orientation.y = fd_->odom_orient_.y();
  arrow_marker.pose.orientation.z = fd_->odom_orient_.z();
  arrow_marker.pose.orientation.w = fd_->odom_orient_.w();

  // Set arrow dimensions
  arrow_marker.scale.x = robot_radius + 0.13;  // Arrow length
  arrow_marker.scale.y = 0.08;                 // Arrow width
  arrow_marker.scale.z = 0.08;                 // Arrow thickness

  // Set arrow color (green)
  arrow_marker.color.r = 10.0 / 255.0;
  arrow_marker.color.g = 255.0 / 255.0;
  arrow_marker.color.b = 10.0 / 255.0;
  arrow_marker.color.a = 1.0;

  // Publish both markers
  robot_marker_pub_->publish(robot_marker);
  robot_marker_pub_->publish(arrow_marker);
}

void ExplorationFSM::confidenceThresholdCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  if (fd_->have_confidence_)
    return;
  fd_->have_confidence_ = true;
  expl_manager_->sdf_map_->object_map2d_->setConfidenceThreshold(msg->data);
}

// Transition FSM state and log the change
void ExplorationFSM::transitState(ROS_STATE new_state, string pos_call)
{
  int pre_s = int(state_);
  state_ = new_state;
  std::cout << "[ " + pos_call + "]: from " + fd_->state_str_[pre_s] + " to " +
              fd_->state_str_[int(new_state)]
       << std::endl;
}
}  // namespace apexnav_planner
