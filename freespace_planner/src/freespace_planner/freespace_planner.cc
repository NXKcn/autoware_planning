#include <chrono>
#include "acfw/rte/services/Logger.h"

#include "freespace_planner.h"
#include "freespace_planning_algorithms/abstract_algorithm.h"

#include <motion_utils/trajectory/trajectory.h>
#include <tier4_autoware_utils/geometry/geometry.h>
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include "builtin_interfaces/msg/time.h"
#include <motion_utils/motion_utils.h>

#include <algorithm>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <cmath>


namespace
{
using AC_ROS::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using TrajectoryPoints = std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>;
using freespace_planning_algorithms::AstarSearch;
using freespace_planning_algorithms::MakePlaneStatus;
using freespace_planning_algorithms::PlannerWaypoint;
using freespace_planning_algorithms::PlannerWaypoints;
using freespace_planning_algorithms::RRTStar;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::geometry_msgs::msg::PoseArray;
using AC_ROS::geometry_msgs::msg::PoseStamped;
using AC_ROS::geometry_msgs::msg::TransformStamped;
using AC_ROS::geometry_msgs::msg::Twist;
using AC_ROS::nav_msgs::msg::Odometry;
using AC_ROS::tier4_planning_msgs::msg::Scenario;
using AC_ROS::diagnostic_msgs::msg::DiagnosticStatus;
using AC_ROS::builtin_interfaces::msg::Time;

#define DISTANCE_FRONT 2.0
#define DISTANCE_BACK 3.0

double getDist(const Pose & src, const Pose & des)
{
  double dx = des.position.x - src.position.x;
  double dy = des.position.y - src.position.y;
  return std::sqrt(dx * dx + dy * dy);
}

bool isActive(const std::shared_ptr<Scenario> & scenario)
{
  if (!scenario) {
    return false;
  }

  const auto & s = scenario->activating_scenarios;
  if (std::find(std::begin(s), std::end(s), 
    AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING) != std::end(s)) {
    return true;
  }

  return false;
}

ACRT::geometry_msgs::msg::PoseArray trajectory2PoseArray2ACRT(const Trajectory & trajectory)
{
  ACRT::geometry_msgs::msg::PoseArray pose_array;
  pose_array.header = trajectory.header;

  for (const auto & point : trajectory.points) {
    pose_array.poses.push_back(point.pose);
  }
  return pose_array;
}

ACRT::autoware_auto_planning_msgs::msg::Trajectory trajectory2ACRT(const Trajectory & trajectory)
{
  ACRT::autoware_auto_planning_msgs::msg::Trajectory pub_trajectory;
  pub_trajectory.header = trajectory.header;
  pub_trajectory.points = trajectory.points;
  return pub_trajectory;
}

void doTrajectoryPublish(
  comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> & pub_provider,
  const Trajectory & trajectory)
{
  auto trajectory_pub = trajectory2ACRT(trajectory);
  pub_provider.sendEvent(&trajectory_pub);
}

void doPoseArrayPublish(
  comm::SOAService<ACRT::geometry_msgs::msg::PoseArrayProvider> & pub_provider, 
  const Trajectory & trajectory)
{
  auto pose_array_pub = trajectory2PoseArray2ACRT(trajectory);
  pub_provider.sendEvent(&pose_array_pub);
}

PoseArray trajectory2PoseArray(const Trajectory & trajectory)
{
  PoseArray pose_array;
  pose_array.header = trajectory.header;

  for (const auto & point : trajectory.points) {
    pose_array.poses.push_back(point.pose);
  }

  return pose_array;
}

std::vector<size_t> getReversingIndices(const Trajectory & trajectory)
{
  std::vector<size_t> indices;

  for (size_t i = 0; i < trajectory.points.size() - 1; ++i) {
    if (
      trajectory.points.at(i).longitudinal_velocity_mps *
        trajectory.points.at(i + 1).longitudinal_velocity_mps <
      0) {
      indices.push_back(i);
    }
  }

  return indices;
}

size_t getNextTargetIndex(
  const size_t trajectory_size, const std::vector<size_t> & reversing_indices,
  const size_t current_target_index)
{
  if (!reversing_indices.empty()) {
    for (const auto reversing_index : reversing_indices) {
      if (reversing_index > current_target_index) {
        return reversing_index;
      }
    }
  }

  return trajectory_size - 1;
}

Trajectory getPartialTrajectory(
  const Trajectory & trajectory, const size_t start_index, const size_t end_index)
{
  Trajectory partial_trajectory;
  partial_trajectory.header = trajectory.header;
  partial_trajectory.header.stamp = migration_utils::getTimeStampNow();

  partial_trajectory.points.reserve(trajectory.points.size());
  for (size_t i = start_index; i <= end_index; ++i) {
    partial_trajectory.points.push_back(trajectory.points.at(i));
  }

  // Modify velocity at start/end point
  if (partial_trajectory.points.size() >= 2) {
    partial_trajectory.points.front().longitudinal_velocity_mps =
      partial_trajectory.points.at(1).longitudinal_velocity_mps;
  }
  if (!partial_trajectory.points.empty()) {
    partial_trajectory.points.back().longitudinal_velocity_mps = 0;
  }

  return partial_trajectory;
}

double calcDistance2d(const Trajectory & trajectory, const Pose & pose)
{
  const auto idx = motion_utils::findNearestIndex(trajectory.points, pose.position);
  return tier4_autoware_utils::calcDistance2d(trajectory.points.at(idx), pose);
}

Pose transformPose(const Pose & pose, const TransformStamped & transform)
{
  PoseStamped transformed_pose;
  PoseStamped orig_pose;
  orig_pose.pose = pose;
  tf2::doTransform(orig_pose, transformed_pose, transform);

  return transformed_pose.pose;
}

Trajectory createTrajectory(
  const PoseStamped & current_pose, const PlannerWaypoints & planner_waypoints,
  const double & velocity, const double & backward_velocity)
{
  Trajectory trajectory;
  trajectory.header = planner_waypoints.header;

  for (const auto & awp : planner_waypoints.waypoints) {
    TrajectoryPoint point;

    point.pose = awp.pose.pose;

    point.pose.position.z = current_pose.pose.position.z;  // height = const

    // switch sign by forward/backward
    // point.longitudinal_velocity_mps = (awp.is_back ? -1 : 1) * point.longitudinal_velocity_mps;
    point.longitudinal_velocity_mps = (awp.is_back ? -1 * backward_velocity / 3.6 : 1 * velocity / 3.6);

    trajectory.points.push_back(std::move(point));
  }

  return trajectory;
}

Trajectory createStopTrajectory(const PoseStamped & current_pose)
{
  PlannerWaypoints waypoints;
  PlannerWaypoint waypoint;

  waypoints.header.stamp = migration_utils::getTimeStampNow();
  waypoints.header.frame_id = current_pose.header.frame_id;
  waypoint.pose.header = waypoints.header;
  waypoint.pose.pose = current_pose.pose;
  waypoint.is_back = false;
  waypoints.waypoints.push_back(std::move(waypoint));

  return createTrajectory(current_pose, waypoints, 0.0, 0.0);
}

Trajectory createStopTrajectory(const Trajectory & trajectory)
{
  Trajectory stop_trajectory = trajectory;
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    stop_trajectory.points.at(i).longitudinal_velocity_mps = 0.0;
  }
  return stop_trajectory;
}

bool isStopped(
  const std::deque<std::shared_ptr<Odometry>> & odom_buffer, const double th_stopped_velocity_mps)
{
  for (const auto & odom : odom_buffer) {
    if (std::abs(odom->twist.twist.linear.x) > th_stopped_velocity_mps) {
      return false;
    }
  }
  return true;
}

bool isInLane(
  const std::shared_ptr<lanelet::LaneletMap>& lanelet_map_ptr, 
  const AC_ROS::geometry_msgs::msg::Point& pose)
{
  const auto & p = pose;
  const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);
  std::vector<std::pair<double, lanelet::Lanelet>> nearest_lanelets = 
    lanelet::geometry::findNearest(lanelet_map_ptr->laneletLayer, search_point.basicPoint2d(), 1);
  
  if (nearest_lanelets.empty()) { 
    return false; 
  }

  const auto nearest_lanelet = nearest_lanelets.front().second;

  return lanelet::geometry::within(search_point, nearest_lanelet.polygon3d());
}

}  // namespace

namespace wch_design
{
namespace planning
{

//Initialize the runnable instance when it starts
bool Freespace_planner::init() noexcept
{
    std::cout << " Freespace_planner init() !!! " << std::endl;
    auto ret = Freespace_plannerBase::init();
    if (!ret)
    {
        ErrorLog("Freespace_planner runnable init failure !");
        return false;
    }

    // Get a CSClient instance; 
    acfw::cs::client::CSClient& cs_client = acfw::cs::client::CSClient::instance();

    // Start the client with your parameter file
    acfw::cs::client::ErrorCode result = cs_client.start("conf/user_parameters.json");

    if (result == acfw::cs::client::ErrorCode::SUCCESS){
        InfoLog("Freespace_planner cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED){
        InfoLog("Freespace_planner cs is already");
    }
    else{
        WarnLog("Freespace_planner cs init fail : %d", (int)result);
    }

    // NodeParam
    {
      auto & p = node_param_;
      p.planning_algorithm = static_cast<acfw::cs::client::String>(cs_client.get({FSP_PARAM, "planning_algorithm"}));
      p.waypoints_velocity = cs_client.get({FSP_PARAM, "waypoints_velocity"});
      p.waypoints_backward_velocity = cs_client.get({FSP_PARAM, "waypoints_backward_velocity"});
      p.lift_velocity = cs_client.get({FSP_PARAM, "lift_velocity"});
      p.is_showing_debug_info = cs_client.get({FSP_PARAM, "is_showing_debug_info_"});
      p.update_rate = cs_client.get({FSP_PARAM, "update_rate"});
      p.th_arrived_distance_m = cs_client.get({FSP_PARAM, "th_arrived_distance_m"});
      p.th_stopped_time_sec = cs_client.get({FSP_PARAM, "th_stopped_time_sec"});
      p.th_stopped_velocity_mps = cs_client.get({FSP_PARAM, "th_stopped_velocity_mps"});
      p.th_course_out_distance_m = cs_client.get({FSP_PARAM, "th_course_out_distance_m"});
      p.vehicle_shape_margin_m = cs_client.get({FSP_PARAM, "vehicle_shape_margin_m"});
      p.replan_when_obstacle_found = cs_client.get({FSP_PARAM, "replan_when_obstacle_found"});
      p.replan_when_course_out = cs_client.get({FSP_PARAM, "replan_when_course_out"});

      auto & sqp = sqp_param_;
      sqp.sqp_fem_weight_fem_pos_deviation = cs_client.get({FSP_PARAM, "sqp_fem_weight_fem_pos_deviation"});
      sqp.sqp_fem_weight_path_length = cs_client.get({FSP_PARAM, "sqp_fem_weight_path_length"});
      sqp.sqp_fem_weight_ref_deviation = cs_client.get({FSP_PARAM, "sqp_fem_weight_ref_deviation"});
      sqp.sqp_fem_weight_curvature_constraint_slack_var = cs_client.get({FSP_PARAM, "sqp_fem_weight_curvature_constraint_slack_var"});
      sqp.sqp_min_radius = cs_client.get({FSP_PARAM, "sqp_min_radius"});
      sqp.sqp_fem_max_iter = cs_client.get({FSP_PARAM, "sqp_fem_max_iter"});
      sqp.sqp_fem_time_limit = cs_client.get({FSP_PARAM, "sqp_fem_time_limit"});
      sqp.sqp_fem_verbose = cs_client.get({FSP_PARAM, "sqp_fem_verbose"});
      sqp.sqp_fem_scaled_termination = cs_client.get({FSP_PARAM, "sqp_fem_scaled_termination"});
      sqp.sqp_fem_warm_start = cs_client.get({FSP_PARAM, "sqp_fem_warm_start"});
      sqp.sqp_pen_max_iter = cs_client.get({FSP_PARAM, "sqp_pen_max_iter"});
      sqp.sqp_sub_max_iter = cs_client.get({FSP_PARAM, "sqp_sub_max_iter"});
      sqp.sqp_ftol = cs_client.get({FSP_PARAM, "sqp_ftol"});
      sqp.sqp_ctol = cs_client.get({FSP_PARAM, "sqp_ctol"});
      sqp.sqp_fem_bounds_around_refs_range = cs_client.get({FSP_PARAM, "sqp_fem_bounds_around_refs_range"});
      sqp.is_smoother = cs_client.get({FSP_PARAM, "is_smoother"});
    }

    // set vehicle_info
    {
      const auto vehicle_info = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
      vehicle_shape_.length = vehicle_info.vehicle_length_m;
      vehicle_shape_.width = vehicle_info.vehicle_width_m;
      vehicle_shape_.base2back = vehicle_info.rear_overhang_m;
    }
    // Planning
    initializePlanningAlgorithm(cs_client);

    qp_path_smoother_.Init(sqp_param_);
    {
      if(!updater_.init())
      {
        ErrorLog("failed to init updater");
        return false;
      }
      // // updater_.setHardwareID ("planning_error_monitor");
      // // updater_.add(
      // //   "trajectory_point_validation", this, &PlanningErrorMonitorNode:: onTrajectoryPointValueChecker);
      updater_.setHardwareID("freespace_error_monitor");
      updater_.add("AstarSearch_time_validation", this, &Freespace_planner::AstarTimeLimitCheck);
      updater_.add("AstarSearch_validation", this, &Freespace_planner::AstarAlgorithmsCheck);
      updater_.add("AstarSearch_goal_map_validation", this, &Freespace_planner::AstarGoalMapCheck);
      updater_.add("AstarSearch_goal_coll_validation", this, &Freespace_planner::AstarGoalCollCheck);
      updater_.add("AstarSearch_start_map_validation", this, &Freespace_planner::AstarStartMapCheck);
      updater_.add("AstarSearch_start_coll_validation", this, &Freespace_planner::AstarStartCollCheck);
      updater_.add("Request_Manual_Override_After_Replan_Failure", this, &Freespace_planner::RequestManualOverrideAfterReplanFailure);
    }

    // Start timer
    if (!initTimer(100, 0))
    {
        ErrorLog("failed to init timer");
        return false;
    }
    // 如果控制数据不是1，则设置规划状态为false，并调用change_state()函数
    // if(controlData_ != 1)
    // {
    //   planning_state_ = false;
    //   change_state();
    // }
    return true;
}

bool Freespace_planner::initTimer(const int &period_ms, const int &delay)
{
    timer_.create(*this,
        std::chrono::milliseconds(period_ms),
        acfw::rte::utils::FunctionBuilder(&Freespace_planner::onTimer, *this));
    timer_.startAfter(std::chrono::seconds(delay));

    return true;
}

PlannerCommonParam Freespace_planner::getPlannerCommonParam(CSClient& cli)
{
  PlannerCommonParam p;
  // search configs
  p.time_limit = cli.get({FSP_PARAM, "time_limit"});
  p.minimum_turning_radius = cli.get({FSP_PARAM, "minimum_turning_radius"});
  p.maximum_turning_radius = cli.get({FSP_PARAM, "maximum_turning_radius"});
  p.turning_radius_size = cli.get({FSP_PARAM, "turning_radius_size"});
  p.maximum_turning_radius = std::max(p.maximum_turning_radius, p.minimum_turning_radius);
  p.turning_radius_size = std::max(p.turning_radius_size, 1);
  p.Length_line_segment = cli.get({FSP_PARAM, "Length_line_segment"});

  p.theta_size = cli.get({FSP_PARAM, "theta_size"});
  p.angle_goal_range = cli.get({FSP_PARAM, "angle_goal_range"});
  p.curve_weight = cli.get({FSP_PARAM, "curve_weight"});
  p.reverse_weight = cli.get({FSP_PARAM, "reverse_weight"});
  p.lateral_goal_range = cli.get({FSP_PARAM, "lateral_goal_range"});
  p.longitudinal_goal_range = cli.get({FSP_PARAM, "longitudinal_goal_range"});

  // costmap configs
  p.obstacle_threshold = cli.get({FSP_PARAM, "obstacle_threshold"});

  return p;
}

void Freespace_planner::AstarTimeLimitCheck(DiagnosticStatusWrapper & stat)
{
  if (plan_status_ == MakePlaneStatus::FAILURE_TIME_LIMIT) {
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar solution timeout");
    return;
  }else{
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "No Astar message was set");
    return;
  }
}

void Freespace_planner::AstarAlgorithmsCheck(DiagnosticStatusWrapper & stat)
{
  if (plan_status_ == MakePlaneStatus::FAILURE_ASTAR) {
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar algorithms");
    return;
  }else{
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "No Astar message was set");
    return;
  }
}

void Freespace_planner::AstarGoalMapCheck(DiagnosticStatusWrapper & stat)
{
  if (plan_status_ == MakePlaneStatus::FAILURE_ASTAR_GOAL_HIT_MAP_NODE) {
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar goal hit cost map");
    return;
  }else{
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "No Astar message was set");
    return;
  }
}

void Freespace_planner::AstarGoalCollCheck(DiagnosticStatusWrapper & stat)
{
  if (plan_status_ == MakePlaneStatus::FAILURE_ASTAR_GOAL_HIT_COLL_NODE) {
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar goal has a collision");
    return;
  }else{
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "No Astar message was set");
    return;
  }
}

void Freespace_planner::AstarStartMapCheck(DiagnosticStatusWrapper & stat)
{
  if (plan_status_ == MakePlaneStatus::FAILURE_ASTAR_START_HIT_MAP_NODE) {
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar start hit cost map");
    return;
  }else{
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "No Astar message was set");
    return;
  }
}

void Freespace_planner::AstarStartCollCheck(DiagnosticStatusWrapper & stat)
{
  if (plan_status_ == MakePlaneStatus::FAILURE_ASTAR_START_HIT_COLL_NODE) {
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar start has a collision");
    return;
  }else{
    stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "No Astar message was set");
    return;
  }
}

void Freespace_planner::RequestManualOverrideAfterReplanFailure(DiagnosticStatusWrapper & stat)
{
  if(course_out_and_replan_max_){
    const std::string error_msg = 
      "[Freespace_planner]:request Manual Override Or Remote Driving After replanning Failure:";
    const auto diag_level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR; 
    stat.summary(diag_level, error_msg);
    return;
  }
  else{
    const std::string error_msg = "[Freespace_planner]:Normal ";
    const auto diag_level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK; 
    stat.summary(diag_level, error_msg);
    return;
  }
}

// void Freespace_planner::AstarGoalCheck(DiagnosticStatusWrapper & stat)
// {
//   // switch
//   case MakePlaneStatus::SUCCESS:
//     InfoLog("Planning succeeded.");
//     break;
//   case MakePlaneStatus::FAILURE_TIME_LIMIT:
//     InfoLog("Planning failed due to time limit.");
//     break;
//   case MakePlaneStatus::FAILURE_NO_PATH_FOUND:
//     InfoLog("Planning failed because no path was found.");
//     break;
//   case MakePlaneStatus::FAILURE:
//     InfoLog("Planning failed for an unknown reason.");
//     break;
//   if (plan_status_ == MakePlaneStatus::FAILURE_GOAL_NODE) {
//     stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::WARN, "Planning failed due to Astar solution timeout");
//     return;
//     // stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "The Astar solution did not time limit");
//   }else{
//     stat.summary(AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK, "The Astar solution did not time limit");
//     return;
//   }
// }

void Freespace_planner::planningStatus_callback(
const std::shared_ptr<AC_ROS::kq_msgs::msg::GoalReached> msg)
{
  planningStatus_ = msg->status;
}

void Freespace_planner::controlData_callback(const std::shared_ptr<AC_ROS::std_msgs::msg::UInt8> msg)
{
  controlData_ = msg->data;
}

void Freespace_planner::replan_count_threshold_callback(const std::shared_ptr<AC_ROS::std_msgs::msg::UInt8> msg)
{
  replan_count_threshold_ = msg->data;
}

// void Freespace_planner::change_state()
// {
//   auto bool_msg = ACRT::std_msgs::msg::Bool();
//   bool_msg.data = planning_state_;
//   m_planning_state_pub_Provider.sendEvent(&bool_msg);
// }

void Freespace_planner::onRoute(const std::shared_ptr<LaneletRoute> msg)
{
  route_ = msg;
}

void Freespace_planner::onControlMode(const std::shared_ptr<ControlModeReport> msg)
{
  last_control_mode_ = control_mode_;
  control_mode_ = msg;
}

bool objcheck_ = false; //test

void Freespace_planner::on_goal2(const std::shared_ptr<PoseStamped> msg)
{
  // if (!route_) return; //没有收到route数据,则不进行处理
  on_goal2_flag_ = true;
  replan_count_ = 0;
  course_out_and_replan_max_ = false;
  reset();

  goal_pose2_ptr_ = msg;
  if (lanelet_map_ptr_ != nullptr) {
    use_back_ = !isInLane(lanelet_map_ptr_, goal_pose2_ptr_->pose.position);
  }
}

void Freespace_planner::on_goal1(const std::shared_ptr<PoseStamped> msg)
{
  on_goal2_flag_ = false;
  goal_pose_ = *msg;
}

void Freespace_planner::onOccupancyGrid(const std::shared_ptr<OccupancyGrid> msg)
{
  occupancy_grid_ = msg;
}

void Freespace_planner::onScenario(const std::shared_ptr<Scenario> msg) 
{ 
  scenario_ = msg; 
}

void Freespace_planner::onOdometry(const std::shared_ptr<Odometry> msg)
{
  odom_ = msg;

  odom_buffer_.push_back(msg);

  // Delete old data in buffer
  while (true) {
    const auto time_diff = migration_utils::getDuration(msg->header.stamp, odom_buffer_.front()->header.stamp);

    if ((migration_utils::getSecFromDuration(time_diff) < node_param_.th_stopped_time_sec) 
        && migration_utils::getSecFromDuration(time_diff) >= 0.0) {
      break;
    }

    odom_buffer_.pop_front();
  }
}

bool Freespace_planner::isPlanRequired()
{
  if (trajectory_.points.empty()) {
    return true;
  }

  if (node_param_.replan_when_obstacle_found && objcheck_) {
    algo_->setMap(*occupancy_grid_);

    const size_t nearest_index_partial =
      motion_utils::findNearestIndex(partial_trajectory_.points, current_pose_.pose.position);
    const size_t end_index_partial = partial_trajectory_.points.size() - 1;

    const auto forward_trajectory =
      getPartialTrajectory(partial_trajectory_, nearest_index_partial, end_index_partial);

    const bool is_obstacle_found =
      algo_->hasObstacleOnTrajectory(trajectory2PoseArray(forward_trajectory));
    if (is_obstacle_found) {
      InfoLog("Found obstacle");
      return true;
    }
  }

  // if ((node_param_.replan_when_course_out) 
  //     && (last_control_mode_->mode != control_mode_->mode) 
  //     && (control_mode_->mode == ControlModeReport_Constants::AUTONOMOUS)) {
  //   const bool is_course_out =
  //     calcDistance2d(trajectory_, current_pose_.pose) > node_param_.th_course_out_distance_m;
  //   if (is_course_out) {
  //     InfoLog("Course out");
  //     return true;
  //   }
  // }
  // if (((node_param_.replan_when_course_out)&&(control_mode_->mode==ControlModeReport::AUTONOMOUS)) {
  if (replan_count_threshold_ > 0 
    && node_param_.replan_when_course_out 
    && (isStopped(odom_buffer_, node_param_.th_stopped_velocity_mps))) {
    // @why 新增功能异常场景重调度：
    // 判定自车与规划轨迹偏差距离较大，车辆处于停止状态，且自车状态处于自动驾驶状态时，认为需要进行重规划
    // 若重规划次数超过设定阈值，则向云端报故障，由云端进行远程协助处理
    // replan_count_ 记录重规划次数
    // replan_count_threshold_ 设定重规划次数阈值
    const bool is_course_out =
        calcDistance2d(trajectory_, current_pose_.pose) > node_param_.th_course_out_distance_m;

    if (replan_count_ > replan_count_threshold_) {
        if (is_course_out) {
            course_out_and_replan_max_ = true;
        } else {
            // 这里认为 当云端处理完脱困情况，将course_out_and_replan_max_ 置为false，然后再进行正常的规划。
            course_out_and_replan_max_ = false;
        }
    }

    if (is_course_out) {
        replan_count_ += 1;
        InfoLog("Course out");
        return true;
    } else {
        // 认为当前处理完成重规划，重置replan_count_
        replan_count_ = 0;
    }
  }
  return false;
}

void Freespace_planner::updateTargetIndex(bool &change_target_index)
{
  const auto is_near_target =
    tier4_autoware_utils::calcDistance2d(trajectory_.points.at(target_index_), current_pose_) <
    node_param_.th_arrived_distance_m;

  const auto is_stopped = isStopped(odom_buffer_, node_param_.th_stopped_velocity_mps);

  if (is_near_target && is_stopped) {
    const auto new_target_index =
      getNextTargetIndex(trajectory_.points.size(), reversing_indices_, target_index_);

    if (new_target_index == target_index_) {
      // Finished publishing all partial trajectories
      InfoLog("is_completed_:------------------------%d", target_index_);
      is_completed_ = true;
      InfoLogThrottle(1000, "Freespace planning completed");
      ACRT::std_msgs::msg::Bool is_completed_msg;
      is_completed_msg.data = is_completed_;
      m_parking_state_pub_Provider.sendEvent(&is_completed_msg);
      // parking_state_pub_->publish(is_completed_msg);
    } else {
      // Switch to next partial trajectory
      InfoLog("Switch to next partial trajectory:------------------------%d", target_index_);
      change_target_index = true;
      prev_target_index_ = target_index_;
      target_index_ =
        getNextTargetIndex(trajectory_.points.size(), reversing_indices_, target_index_);
    }
  }
}

void Freespace_planner::onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle)
{
  // Check all inputs are ready
  if (!occupancy_grid_ || !scenario_ || !odom_ || !goal_pose2_ptr_) {
    return;
  }
  
  //Get current pose
  current_pose_.pose = odom_->pose.pose;
  current_pose_.header = odom_->header;

  // 替换为当前目标点的距离
  //if((!isActive(scenario_)) || (!on_goal2_flag_))
  if((!isActive(scenario_)) && (!on_goal2_flag_)){
    // reset();
    return;
  }

  //std::cout << "Freespace_planner onTimer() 1 " << std::endl;

  if (is_completed_) {
    partial_trajectory_.header = odom_->header;
    const auto stop_trajectory = createStopTrajectory(partial_trajectory_);
    doTrajectoryPublish(m_trajectory_pub_Provider, stop_trajectory);  
    return;
  }

  if (current_pose_.header.frame_id == "") {
    return;
  }

  bool run_osqp = false;
  if (isPlanRequired()) {
    // Stop before planning new trajectory
    const auto stop_trajectory = partial_trajectory_.points.empty()
                                   ? createStopTrajectory(current_pose_)
                                   : createStopTrajectory(partial_trajectory_);

    doTrajectoryPublish(m_trajectory_pub_Provider, stop_trajectory);
    doPoseArrayPublish(m_debug_pose_array_pub_Provider, stop_trajectory);
    doPoseArrayPublish(m_debug_partial_pose_array_pub_Provider, stop_trajectory);
    reset();

    // Plan new trajectory
    // plan_status_ = planTrajectory();
    // updater_.force_update();
    // run_osqp = true;
    // std::cout<<" run_osqp :: isPlanRequired "<<std::endl;
    
    plan_status_ = planTrajectory();
    updater_.force_update();
    run_osqp = true;
  }

  // StopTrajectory
  if (trajectory_.points.size() <= 1) {
    return;
  }

  // Update partial trajectory
  bool change_target_index = false;
  updateTargetIndex(change_target_index);
  partial_trajectory_ = getPartialTrajectory(trajectory_, prev_target_index_, target_index_);

  // Publish messages
  // doTrajectoryPublish(m_trajectory_pub_Provider, partial_trajectory_);
  if (change_target_index) {
    run_osqp = true;
  }

  // 计算点到点的距离
  // std::cout<<" partial_trajectory_distance "<<std::endl;
  // std::set<double> seen_distances; // 用于存储已经输出过的距离
  // for (size_t i=0;i<partial_trajectory_.points.size()-1;i++){
  //    auto two_point_distance = tier4_autoware_utils::calcDistance2d(partial_trajectory_.points.at(i).pose.position, partial_trajectory_.points.at(i+1).pose.position);
  //    // 四舍五入到小数点后一位,减少浮点数精度问题的影响
  //    double rounded_distance = std::round(two_point_distance * 1000) / 1000.0;
  //    // 检查是否为新距离
  //    if (seen_distances.find(rounded_distance) == seen_distances.end()) {
  //      std::cout << "two_point_distance " << rounded_distance << std::endl;
  //      seen_distances.insert(rounded_distance); //将新距离添加到集合中
  //    }
  // }
  bool use_eb_ = false;
  bool use_lk_sqp_ = true;

  //对于轨迹点数小于等于10的情况,不进行sqp优化
  if (run_osqp && partial_trajectory_.points.size() > 10) {
    // InfoLog(" run_osqp :: opt!!!@@"<<std::endl);
    // run_osqp = false;
    // ===================================================================
    // 判断是否为倒车轨迹
    bool is_reverse = false;
    for (size_t i = 0; i < partial_trajectory_.points.size(); i++) {
      if (partial_trajectory_.points.at(i).longitudinal_velocity_mps < 0) {
        is_reverse = true;
        break;
      }
    }
    // lk sqp code :
    // int eb_size = partial_trajectory_.points.size();
    // @why 在此增加调用 LK : fem pose SQP 的调用逻辑
    if (use_lk_sqp_)
    {
      std::vector<Planning::Trajectory3d> freespace_paths;
      for (size_t i = 0; i < partial_trajectory_.points.size(); i++) {
        auto px = partial_trajectory_.points.at(i).pose.position.x;
        auto py = partial_trajectory_.points.at(i).pose.position.y;
        auto pt = tf2::getYaw(partial_trajectory_.points.at(i).pose.orientation);
        Planning::Trajectory3d trj(px,py,pt);
        freespace_paths.push_back(trj);
      }
      // std::cout << "LK code:: freespace_paths.size() : " << freespace_paths.size() 
      //   << " partial_trajectory_.points.size() : " << partial_trajectory_.points.size() 
      //   << " input last point " << partial_trajectory_.points.at(partial_trajectory_.points.size()-1).pose.position.x 
      //   << " " << partial_trajectory_.points.at(partial_trajectory_.points.size()-1).pose.position.y << std::endl;
      sqp_trajectory_ = Trajectory{};
      if (!qp_path_smoother_.PathSmoothing(freespace_paths)) {
        std::cout << "LK :: sqp failed !!!! " << std::endl;
      } else {
        sqp_trajectory_.header = partial_trajectory_.header;
        for (size_t i = 0; i < freespace_paths.size(); i++) {
          TrajectoryPoint point;
          point.pose.position.x = freespace_paths.at(i).x();
          point.pose.position.y = freespace_paths.at(i).y();
          // if (i == freespace_paths.size()-1){
          // }
          // std::cout << " freespace_paths.at(i).theta() " << freespace_paths.at(i).theta() << std::endl;
          point.longitudinal_velocity_mps = partial_trajectory_.points.at(i).longitudinal_velocity_mps;
          sqp_trajectory_.points.push_back(point);
        }
        // 使用 geometry_utils 计算 quaternion
        // fix 增加倒车的处理
        for (size_t i = 0; i < sqp_trajectory_.points.size(); i++) {
          if (i > 0) {
            if (is_reverse) {
              sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                sqp_trajectory_.points[i - 1].pose.position, sqp_trajectory_.points[i].pose.position);
            } else {
              sqp_trajectory_.points[i].pose.orientation =
                geometry_utils::getQuaternionFromPoints(
                  sqp_trajectory_.points[i].pose.position, sqp_trajectory_.points[i - 1].pose.position);
            }
          } else if (i == 0 && sqp_trajectory_.points.size() > 1) {
            if (is_reverse) {
              sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                sqp_trajectory_.points[i].pose.position, sqp_trajectory_.points[i + 1].pose.position);
            } else {
              sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                sqp_trajectory_.points[i + 1].pose.position, sqp_trajectory_.points[i].pose.position);
            }
          }
        }
        auto sqp_curvatures = points_utils::calcCurvature(sqp_trajectory_.points, 10);
        for (size_t i = 0; i < sqp_trajectory_.points.size(); i++) {
          sqp_trajectory_.points[i].rear_wheel_angle_rad = sqp_curvatures[i];
        }
        doPoseArrayPublish(m_debug_sqp_pose_array_pub_Provider, sqp_trajectory_);
        doTrajectoryPublish(m_sqp_trajectory_pub_Provider, sqp_trajectory_);
      }
    }

    // ===================================================================
    // new osqp code :
    int sqp_iter = 0;
    while (run_osqp && sqp_iter < 10) { // fix me
      // if (run_osqp ){
      // std::cout<<" run_osqp :: opt sqp_iter "<<sqp_iter<<std::endl;
      std::vector<osqpplanning::common::PointXY> input_path_xy_;
      osqpplanning::common::PointXY input_point_xy;
      new_sqp_trajectory_ = Trajectory{};
      size_t goal_index = 0;
      for (size_t i = 0; i < partial_trajectory_.points.size(); i++) {
        input_point_xy.x = partial_trajectory_.points.at(i).pose.position.x;
        input_point_xy.y = partial_trajectory_.points.at(i).pose.position.y;
        input_path_xy_.push_back(input_point_xy);
        if (partial_trajectory_.points.at(i).longitudinal_velocity_mps == 0) {
          goal_index = i;
          break; // 加入终点,对于终点之后的暂时不进行优化
        }
      }
      float radius_min = 20.0;
      auto result_xy = new_qp_path_smoother_.PathSmoothingPlanInXY(input_path_xy_, radius_min);
      if (result_xy.size() > 0 ) {
        // new_sqp_trajectory_ = Trajectory{};
        new_sqp_trajectory_.header = partial_trajectory_.header;
        for(size_t i = 0; i< result_xy.size();i++){
          TrajectoryPoint point;
          point.pose.position.x = result_xy.at(i).x;
          point.pose.position.y = result_xy.at(i).y;
          point.longitudinal_velocity_mps = partial_trajectory_.points.at(i).longitudinal_velocity_mps;
          new_sqp_trajectory_.points.push_back(point);
        }
        // 使用 geometry_utils 计算 quaternion
        for (size_t i = 0; i < new_sqp_trajectory_.points.size(); i++) {
          if (i > 0) {
            if (is_reverse) {
              new_sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                new_sqp_trajectory_.points[i - 1].pose.position, new_sqp_trajectory_.points[i].pose.position);
            }else{
              new_sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                new_sqp_trajectory_.points[i].pose.position, new_sqp_trajectory_.points[i - 1].pose.position);
            }
          } else if (i == 0 && new_sqp_trajectory_.points.size() > 1) {
            if (is_reverse) {
              new_sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                new_sqp_trajectory_.points[i].pose.position, new_sqp_trajectory_.points[i + 1].pose.position);
            }else{
              new_sqp_trajectory_.points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
                new_sqp_trajectory_.points[i + 1].pose.position, new_sqp_trajectory_.points[i].pose.position);
            }
            // if (i == 0 ) {
            // std::cout<<"sqp_trajectory_.points[0].pose.orientation x "<<new_sqp_trajectory_.points[0].pose.orientation.x
            //   << " y " << new_sqp_trajectory_.points[0].pose.orientation.y
            //   << " z " << new_sqp_trajectory_.points[0].pose.orientation.z 
            //   << " w " << new_sqp_trajectory_.points[0].pose.orientation.w
            //   <<std::endl;
            // std::cout<<"new_sqp_trajectory_.points[0].pose.position"<<new_sqp_trajectory_.points[0].pose.position.x<<" "<<new_sqp_trajectory_.points[0].pose.position.y<<std::endl;
            // std::cout<<"new_sqp_trajectory_.points[1].pose.position"<<new_sqp_trajectory_.points[1].pose.position.x<<" "<<new_sqp_trajectory_.points[1].pose.position.y<<std::endl;
            // }
          }
        }
        // 补全终点之后的轨迹
        if (goal_index < partial_trajectory_.points.size()-1) {
          for (size_t i = goal_index+1; i < partial_trajectory_.points.size(); i++) {
            TrajectoryPoint point;
            point = partial_trajectory_.points.at(i);
            point.longitudinal_velocity_mps = 0.0;
            new_sqp_trajectory_.points.push_back(point);
          }
        }
        auto sqp_curvatures = points_utils::calcCurvature(new_sqp_trajectory_.points, 10);
        for (size_t i = 0; i < new_sqp_trajectory_.points.size(); i++) {
          new_sqp_trajectory_.points[i].rear_wheel_angle_rad = sqp_curvatures[i];
        }
        doPoseArrayPublish(m_debug_new_sqp_pose_array_pub_Provider, new_sqp_trajectory_);
        doTrajectoryPublish(m_new_sqp_trajectory_pub_Provider, new_sqp_trajectory_);
        run_osqp = false;
      }else{
        // InfoLog("new :: sqp failed !!!! sqp_iter is "<<sqp_iter<<std::endl);
        run_osqp = true;
        sqp_iter++; // fix me
      }
    }

    // ==========================================
    // eb code
    if (use_eb_) {
      int eb_size = partial_trajectory_.points.size();
      eb_freespace_path_optimizer_ptr_ = std::make_unique<EBPathOptimizer>(eb_size);
      auto opt_result_ = eb_freespace_path_optimizer_ptr_->getOptimizedTrajectoryForFreeSpace(partial_trajectory_);
      auto origin_curvatures = points_utils::calcCurvature(partial_trajectory_.points, 10);
      for (size_t i = 0; i < partial_trajectory_.points.size(); i++) {
        partial_trajectory_.points[i].rear_wheel_angle_rad = origin_curvatures[i];
      }

      if (opt_result_.points.size() > 0) {
        //计算插值点的曲率
        auto eb_curvatures = points_utils::calcCurvature(opt_result_.points, 10);
        // 把轨迹的 rear_wheel_angle_rad 当做曲率使用
        for (size_t i = 0; i < partial_trajectory_.points.size(); i++) {
          opt_result_.points[i].rear_wheel_angle_rad = eb_curvatures[i];
        }
        // InfoLog("@@@ In Freespace EB optimizer succeeded");
        // std::cout<<"opt_result_.points.size()"<<opt_result_.points.size()<<std::endl;
        // std::cout<<"partial_trajectory_.points.size()"<<partial_trajectory_.points.size()<<std::endl;
        doTrajectoryPublish(m_eb_trajectory_pubProvider, opt_result_);
        doPoseArrayPublish(m_debug_partial_eb_pose_array_pub_Provider, opt_result_);
      } else {
        // InfoLog("@@@ In Freespace EB optimizer failed");
      }
    }
  }

  if(run_osqp && partial_trajectory_.points.size() <= 10){
    new_sqp_trajectory_ = Trajectory{};
  }

  doTrajectoryPublish(m_origin_trajectory_pub_Provider, partial_trajectory_);
  doPoseArrayPublish(m_debug_pose_array_pub_Provider, trajectory_);
  doPoseArrayPublish(m_debug_partial_pose_array_pub_Provider, partial_trajectory_);
  
  // Publish messages 输出最终轨迹
  if (new_sqp_trajectory_.points.size() > 0) {
    doTrajectoryPublish(m_trajectory_pub_Provider, sqp_trajectory_);
    // std::cout<<"sqp success !!!! output is new_sqp_trajectory_.points.size() "<<new_sqp_trajectory_.points.size()<<std::endl;
  }else{
    // InfoLog("sqp failed !!!! output is partial_trajectory_.points.size() "<<partial_trajectory_.points.size()<<std::endl);
    doTrajectoryPublish(m_trajectory_pub_Provider, partial_trajectory_);
  }
  objcheck_ = true;
}

Pose poseMove(Pose input_pose, double x_offset, double y_offset) {
  Pose new_pose = input_pose;
  auto yaw = tf2::getYaw(input_pose.orientation);
  new_pose.position.x = input_pose.position.x + x_offset * std::cos(yaw) - y_offset * std::sin(yaw);
  new_pose.position.y = input_pose.position.y + x_offset * std::sin(yaw) + y_offset * std::cos(yaw);
  return new_pose;
}

Pose poseMove(Pose src_pose, Pose dst_pose, double dlen) {
  Pose new_pose = src_pose;
  double len = getDist(src_pose, dst_pose);
  new_pose.position.x = src_pose.position.x + (dst_pose.position.x - src_pose.position.x) * dlen / len;
  new_pose.position.y = src_pose.position.y + (dst_pose.position.y - src_pose.position.y) * dlen / len;

  return new_pose;
}

Pose poseLiftMove(Pose input_pose, Pose target_pose, double distance) {
  Pose new_pose = input_pose;
  double delta_x = target_pose.position.x - input_pose.position.x;
  double delta_y = target_pose.position.y - input_pose.position.y;
  double norm = std::sqrt(delta_x * delta_x + delta_y * delta_y);
  if (norm > 0.0001) { // 防止除以零
    delta_x /= norm;
    delta_y /= norm;
  } else {
    delta_x = 0;
    delta_y = 0;
  }
  // 使用单位方向向量和给定的距离来更新位置
  new_pose.position.x += delta_x * distance;
  new_pose.position.y += delta_y * distance;
  return new_pose;
}

Pose lineCoordinates(Pose input_pose, double lift_position_distance)
{
  Pose new_pose = input_pose;
  auto yaw = tf2::getYaw(input_pose.orientation);
  new_pose.position.x = input_pose.position.x + lift_position_distance * std::cos(yaw);
  new_pose.position.y = input_pose.position.y + lift_position_distance * std::sin(yaw);
  return new_pose;
}

Pose getGoalPose([[maybe_unused]]Pose src, Pose des,bool is_reverse) {
  if (is_reverse) {
    Pose goal_f = poseMove(des, DISTANCE_FRONT, 0.0);
    return goal_f;
  } else {
    Pose goal_b = poseMove(des, -DISTANCE_FRONT, 0.0);
    return goal_b;
  }
}

void genStraightTrajectory(Trajectory & input_trajectory, Pose start_pose, Pose end_pose, double step_size) {
  if (input_trajectory.points.size() < 2) {
    return;
  }
  double dist = getDist(start_pose, end_pose);
  auto new_point = input_trajectory.points.back();
  Pose new_pose = start_pose;
  new_pose.orientation = end_pose.orientation; //直线朝向有偏差,导致拼接有跳变
  while (dist > step_size) {
    new_pose = poseMove(new_pose,end_pose,step_size);
    new_point.pose = new_pose;
    if(input_trajectory.points.size() > 9000) {
      InfoLog("input_trajectory.points.size() > 9000,abort planning, distance is %f",dist);
      return;
    }
    if(getDist(new_pose, input_trajectory.points.back().pose) >= step_size) {
      input_trajectory.points.push_back(new_point);
    }
    dist = getDist(new_pose, end_pose);
  }
  input_trajectory.points.back().longitudinal_velocity_mps = 0.0;//设置最后一个点
  input_trajectory.points.back().pose = end_pose;
}

void setTrajectoryEndPointVelocity(Trajectory & input_trajectory) {
  if (input_trajectory.points.size() < 2) {
    return;
  }
  input_trajectory.points.back().longitudinal_velocity_mps = //将虚拟目标点速度设置为前一个点速度
    input_trajectory.points[input_trajectory.points.size() - 2].longitudinal_velocity_mps;
}

void mergeStraightTrajectory(Trajectory & input_trajectory, Pose end_pose,bool is_reverse) {
  if (input_trajectory.points.size() < 2) {
    return;
  }
  Pose start_pose = input_trajectory.points.back().pose;
  genStraightTrajectory(input_trajectory,start_pose,end_pose,0.5);//0.5为步进距离
  
  Pose new_end_pose = poseMove(end_pose, -DISTANCE_BACK, 0.0);
  if (is_reverse){//停车点尾部
    genStraightTrajectory(input_trajectory, end_pose,new_end_pose, 0.5);//0.5为步进距离
  }
}

bool Freespace_planner::isCospPointValid() {
  if((cusp_point_ptr_ != nullptr) && (goal_pose2_ptr_ != nullptr)) {
    auto duration = migration_utils::getDuration(cusp_point_ptr_->header.stamp, goal_pose2_ptr_->header.stamp);
    InfoLog("###duration.seconds() %f",migration_utils::getSecFromDuration(duration));
    if (std::abs(migration_utils::getSecFromDuration(duration)) < 0.3) {
      InfoLog("###cusp_point_ptr_ is valid");
      return true;
    }else{
      InfoLog("###cusp_point_ptr_ is to old");  
      return false;
    }
  }
  return false;
}
MakePlaneStatus Freespace_planner::executePlanning(const Pose & start_pose, const Pose & goal_pose, Trajectory & trajectory)
{
    InfoLog("-------------------freespace executePlanning()-------------------");
    Pose current_pose_in_costmap_frame = transformPose(start_pose,
        getTransform(occupancy_grid_->header.frame_id, start_pose_.header.frame_id));

    Pose goal_pose_in_costmap_frame = transformPose(goal_pose,
        getTransform(occupancy_grid_->header.frame_id, goal_pose2_ptr_->header.frame_id));

    InfoLog("start_pose: %.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",  
      start_pose.position.x,start_pose.position.y,start_pose.position.z,
      start_pose.orientation.x,start_pose.orientation.y,start_pose.orientation.z,start_pose.orientation.w);
    InfoLog("goal_pose: %.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",  
      goal_pose.position.x,goal_pose.position.y,goal_pose.position.z,
      goal_pose.orientation.x,goal_pose.orientation.y,goal_pose.orientation.z,goal_pose.orientation.w);

    // execute planning
    const auto start = migration_utils::getTimeStampNow();
    MakePlaneStatus result = algo_->makePlan(current_pose_in_costmap_frame, goal_pose_in_costmap_frame, use_back_);
    const auto end = migration_utils::getTimeStampNow();

    InfoLog("Freespace planning: %f [s]", migration_utils::getSecFromDuration(migration_utils::getDuration(start, end)));

    if (result == MakePlaneStatus::SUCCESS) {
        InfoLog("Found goal!");
        // trajectory = 
        //   createTrajectory(current_pose_, algo_->getWaypoints(), node_param_.waypoints_velocity,node_param_.waypoints_backward_velocity);
        trajectory = 
          std::move(createTrajectory(current_pose_, algo_->getWaypoints(), node_param_.waypoints_velocity,node_param_.waypoints_backward_velocity));
    } else {
        InfoLog("Can't find goal...");
        reset();
    }
    return result;
}

void printMakePlaneStatus(MakePlaneStatus status) {
  switch (status) {
    case MakePlaneStatus::SUCCESS: 
      InfoLog("SUCCESS"); 
      break;
    case MakePlaneStatus::FAILURE: 
      InfoLog("FAILURE"); 
      break;
    case MakePlaneStatus::FAILURE_TIME_LIMIT: 
      InfoLog("FAILURE_TIME_LIMIT"); 
      break;
    case MakePlaneStatus::FAILURE_NO_PATH_FOUND: 
      InfoLog("FAILURE_NO_PATH_FOUND"); 
      break;
    case MakePlaneStatus::FAILURE_START_NODE: 
      InfoLog("FAILURE_START_NODE"); 
      break;
    case MakePlaneStatus::FAILURE_GOAL_NODE: 
      InfoLog("FAILURE_GOAL_NODE"); 
      break;
    case MakePlaneStatus::FAILURE_ASTAR_GOAL_HIT_MAP_NODE: 
      InfoLog("FAILURE_ASTAR_GOAL_HIT_MAP_NODE"); 
      break;
    case MakePlaneStatus::FAILURE_ASTAR_GOAL_HIT_COLL_NODE: 
      InfoLog("FAILURE_ASTAR_GOAL_HIT_COLL_NODE"); 
      break;
    case MakePlaneStatus::FAILURE_ASTAR: 
      InfoLog("FAILURE_ASTAR"); 
      break;
    case MakePlaneStatus::FAILURE_ASTAR_START_HIT_MAP_NODE: 
      InfoLog("FAILURE_ASTAR_START_HIT_MAP_NODE"); 
      break;
    case MakePlaneStatus::FAILURE_ASTAR_START_HIT_COLL_NODE: 
      InfoLog("FAILURE_ASTAR_START_HIT_COLL_NODE"); 
      break;
    default: 
      InfoLog("UNKNOWN_STATUS"); 
      break;
    }
}

void genLiftStraightTrajectory(
    Trajectory & input_trajectory, Trajectory & line_trajectory, Pose start_pose, Pose end_pose,
    double step_size,double lift_velocity)
{
    if (input_trajectory.points.size() < 2) {
        return;
    }
    double dist = getDist(start_pose, end_pose);
    auto new_point = input_trajectory.points.front();
    Pose new_pose = end_pose;
    new_pose.orientation = start_pose.orientation;
    new_point.pose = start_pose;
    new_point.longitudinal_velocity_mps = lift_velocity / 3.6;
    line_trajectory.points.push_back(new_point);

    while (dist > step_size) {
        new_pose = poseLiftMove(new_point.pose, end_pose, step_size);

        new_point.pose = new_pose;
        new_point.longitudinal_velocity_mps = lift_velocity / 3.6;

        line_trajectory.points.push_back(new_point);
        dist = getDist(new_point.pose, end_pose);
    }

    // 将line_trajectory中的点插入到trajectory_的前面
    input_trajectory.points.insert(
        input_trajectory.points.begin(), line_trajectory.points.begin(), line_trajectory.points.end());
}

bool Freespace_planner::isReverse()
{
  Trajectory temp_trajectory = Trajectory{};
  executePlanning(start_pose_.pose,goal_pose2_ptr_->pose,temp_trajectory);

  if(temp_trajectory.points.size() > 2) {
    return temp_trajectory.points.at(temp_trajectory.points.size()-2).longitudinal_velocity_mps < 0.0? true:false;
  }else{
    return false;
  }
}

MakePlaneStatus Freespace_planner::planTrajectory()
{
  if (occupancy_grid_ == nullptr) {
    return MakePlaneStatus::FAILURE;
  }

  // Provide robot shape and map for the planner
  algo_->setMap(*occupancy_grid_);

  //确定轨迹起点
  if(isActive(scenario_)){//parking scenario
      start_pose_ = current_pose_;
      InfoLog("###start_pose_ is current_pose_ parking scenario");
  }else{
      start_pose_ = goal_pose_;
      InfoLog("###start_pose_ is goal_pose_");
      if(is_in_lane_ != nullptr){
          if(is_in_lane_->data == false){//自车不在车道内
              start_pose_ = current_pose_;
              InfoLog("###start_pose_ is current_pose_");
          }
      }
  }
  MakePlaneStatus result = MakePlaneStatus::FAILURE;
  if(isCospPointValid()){//经过尖点
      InfoLog(" isCospPointValid() ");
      //起点到尖点轨迹
      result = executePlanning(start_pose_.pose,getGoalPose(start_pose_.pose,cusp_point_ptr_->pose,false),trajectory_);
      InfoLog(" result: %d",(int)result);
      if(result == MakePlaneStatus::SUCCESS) {
          InfoLog("------- start to cusp trajectory success plan ");
          mergeStraightTrajectory(trajectory_,cusp_point_ptr_->pose,false);//添加直线轨迹
          setTrajectoryEndPointVelocity(trajectory_);
      }else{
          InfoLog("------- start to cusp trajectory failed:");
          printMakePlaneStatus(result);
      }
      //尖点到目标点轨迹
      Trajectory temp_trajectory;
      result = executePlanning(cusp_point_ptr_->pose,getGoalPose(cusp_point_ptr_->pose,goal_pose2_ptr_->pose,true),temp_trajectory);


      if(result == MakePlaneStatus::SUCCESS && (temp_trajectory.points.size() > 1)) {
          InfoLog("------- cusp to end trajectory success");

          //轨迹合并
          // trajectory_.points.insert(trajectory_.points.end(),temp_trajectory.points.begin()+1,temp_trajectory.points.end());
          trajectory_.points.insert(
            trajectory_.points.end(),std::make_move_iterator(temp_trajectory.points.begin()+1),
            std::make_move_iterator(temp_trajectory.points.end()));

          mergeStraightTrajectory(trajectory_,goal_pose2_ptr_->pose,true);//添加直线轨迹
          InfoLog("### cusp trajectory merge success");
      }else{
          InfoLog("------- cusp to end trajectory failed:");
          printMakePlaneStatus(result);
      }
  }else if (planningStatus_ == 2 && controlData_ == 1){  // 举斗前进
      AC_ROS::geometry_msgs::msg::Pose new_pose = 
        lineCoordinates(start_pose_.pose,length_line_segment_);
      result = 
        executePlanning(new_pose,goal_pose2_ptr_->pose,trajectory_);//去掉直线拼接
        //添加直线轨迹
      if(result == MakePlaneStatus::SUCCESS) {
          InfoLog("### lift trajectory merge success");

          Trajectory line_trajectory;
          genLiftStraightTrajectory(
            trajectory_,line_trajectory,start_pose_.pose,new_pose,0.5,node_param_.lift_velocity);

          // planning_state = true;
          // change_state();

      }
  }else{
      bool is_reverse = isReverse();
      InfoLog(" is_reverse: %d",(int)is_reverse);
      if(use_back_){
        result = executePlanning(
          start_pose_.pose,getGoalPose(start_pose_.pose,goal_pose2_ptr_->pose,is_reverse),
          trajectory_);
        InfoLog(" result: %d",(int)result);
        //添加直线轨迹
        if(result == MakePlaneStatus::SUCCESS) {
            setTrajectoryEndPointVelocity(trajectory_);
            mergeStraightTrajectory(trajectory_,goal_pose2_ptr_->pose,is_reverse);//添加直线轨迹
            InfoLog("### trajectory merge success");
        }
      }else{//对于输出freespace区域的情况，不对规划轨迹添加直线
        result = executePlanning(
          start_pose_.pose,goal_pose2_ptr_->pose,trajectory_);

      }
  }

  switch (result) {
    case MakePlaneStatus::SUCCESS:
        InfoLog("Found goal!");
        if(trajectory_.points.size() > 1) {
            reversing_indices_ = getReversingIndices(trajectory_);
            prev_target_index_ = 0;
            target_index_ = 
              getNextTargetIndex(trajectory_.points.size(), reversing_indices_, prev_target_index_);
        }
        return result;
    case MakePlaneStatus::FAILURE_TIME_LIMIT:
        InfoLog("FAILURE_TIME_LIMIT,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_NO_PATH_FOUND:
        InfoLog("FAILURE_NO_PATH_FOUND,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_START_NODE:
        InfoLog("FAILURE_START_NODE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_GOAL_NODE:
        InfoLog("FAILURE_GOAL_NODE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE:
        InfoLog("FAILURE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_ASTAR_GOAL_HIT_MAP_NODE:
        InfoLog("FAILURE_ASTAR_GOAL_HIT_MAP_NODE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_ASTAR_GOAL_HIT_COLL_NODE:
        InfoLog("FAILURE_ASTAR_GOAL_HIT_COLL_NODE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_ASTAR_START_HIT_MAP_NODE:
        InfoLog("FAILURE_ASTAR_START_HIT_MAP_NODE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_ASTAR_START_HIT_COLL_NODE:
        InfoLog("FAILURE_ASTAR_START_HIT_COLL_NODE,Planning failed...");
        reset();
        return result;
    case MakePlaneStatus::FAILURE_ASTAR:
        InfoLog("FAILURE_ASTAR,Planning failed...");
        reset();
        return result;
    default:
        InfoLog("others,Planning failed...");
        reset();
        return result;
  }
}

void Freespace_planner::reset()
{
  trajectory_ = Trajectory{};
  partial_trajectory_ = Trajectory{};
  is_completed_ = false;
  ACRT::std_msgs::msg::Bool is_completed_msg;
  is_completed_msg.data = is_completed_;
  m_parking_state_pub_Provider.sendEvent(&is_completed_msg);
}

TransformStamped Freespace_planner::getTransform(
  const std::string & from, const std::string & to)
{
  TransformStamped tf;
  // frame_id all map, don't transform
  return tf;
}

void Freespace_planner::initializePlanningAlgorithm(CSClient& cli)
{
  // Extend robot shape
  freespace_planning_algorithms::VehicleShape extended_vehicle_shape = vehicle_shape_;
  const double margin = node_param_.vehicle_shape_margin_m;
  extended_vehicle_shape.length += margin;
  extended_vehicle_shape.width += margin;
  extended_vehicle_shape.base2back += margin / 2;

  const auto planner_common_param = getPlannerCommonParam(cli);

  length_line_segment_ = planner_common_param.Length_line_segment;

  const auto algo_name = node_param_.planning_algorithm;

  // initialize specified algorithm
  if (algo_name == "astar") {
    freespace_planning_algorithms::AstarParam astar_param;
    astar_param.only_behind_solutions = cli.get({FSP_PARAM, "astar_only_behind_solutions"});
    astar_param.use_back = cli.get({FSP_PARAM, "astar_use_back"});
    astar_param.distance_heuristic_weight = cli.get({FSP_PARAM, "astar_distance_heuristic_weight"});

    algo_ = std::make_unique<AstarSearch>(planner_common_param, extended_vehicle_shape, astar_param);
  } else if (algo_name == "rrtstar") {
    freespace_planning_algorithms::RRTStarParam rrtstar_param;
    rrtstar_param.enable_update = cli.get({FSP_PARAM, "rrtstar_enable_update"});
    rrtstar_param.use_informed_sampling = cli.get({FSP_PARAM, "rrtstar_use_informed_sampling"});
    rrtstar_param.max_planning_time = cli.get({FSP_PARAM, "rrtstar_max_planning_time"});
    rrtstar_param.neighbor_radius = cli.get({FSP_PARAM, "rrtstar_neighbor_radius"});
    rrtstar_param.margin = cli.get({FSP_PARAM, "margin"});

    algo_ = std::make_unique<RRTStar>(planner_common_param, extended_vehicle_shape, rrtstar_param);
  } else {
    throw std::runtime_error("No such algorithm named " + algo_name + " exists.");
  }
  InfoLogStream("initialize planning algorithm: " << algo_name);
}
//Export the runnable(Freespace_planner) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Freespace_planner)


}
}