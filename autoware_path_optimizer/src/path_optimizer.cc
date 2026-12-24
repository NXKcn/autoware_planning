#include "path_optimizer.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"

#include "autoware/interpolation/spline_interpolation_points_2d.h"
#include "autoware/motion_utils/marker/marker_helper.h"
#include "autoware/motion_utils/trajectory/conversion.h"
#include "autoware/path_optimizer/debug_marker.h"
#include "autoware/path_optimizer/utils/geometry_utils.h"
#include "autoware/path_optimizer/utils/trajectory_utils.h"
#include "autoware_utils/geometry/geometry.h"

#include "time_utils/time_utils.h"
#include "builtin_interfaces.h"

#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace wch_design
{
namespace planning
{
namespace
{
template <class T>
std::vector<T> concatVectors(const std::vector<T> & prev_vector, const std::vector<T> & next_vector)
{
  std::vector<T> concatenated_vector;
  concatenated_vector.insert(concatenated_vector.end(), prev_vector.begin(), prev_vector.end());
  concatenated_vector.insert(concatenated_vector.end(), next_vector.begin(), next_vector.end());
  return concatenated_vector;
}

[[maybe_unused]] StringStamped createStringStamped(
  const Time & now, const std::string & data)
{
  StringStamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}

[[maybe_unused]] Float64Stamped createFloat64Stamped(const Time & now, const float & data)
{
  Float64Stamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}

void setZeroVelocityAfterStopPoint(std::vector<TrajectoryPoint> & traj_points)
{
  const auto opt_zero_vel_idx = autoware::motion_utils::searchZeroVelocityIndex(traj_points);
  if (opt_zero_vel_idx) {
    for (size_t i = opt_zero_vel_idx.value(); i < traj_points.size(); ++i) {
      traj_points.at(i).longitudinal_velocity_mps = 0.0;
    }
  }
}

bool hasZeroVelocity(const TrajectoryPoint & traj_point)
{
  constexpr double zero_vel = 0.0001;
  return std::abs(traj_point.longitudinal_velocity_mps) < zero_vel;
}

std::vector<double> calcSegmentLengthVector(const std::vector<TrajectoryPoint> & points)
{
  std::vector<double> segment_length_vector;
  for (size_t i = 0; i < points.size() - 1; ++i) {
    const double segment_length = autoware_utils::calc_distance2d(points.at(i), points.at(i + 1));
    segment_length_vector.push_back(segment_length);
  }
  return segment_length_vector;
}

ACRT::autoware_auto_planning_msgs::msg::Trajectory doTrajectoryGalactic2ACRT(
  const AC_ROS::autoware_planning_msgs::msg::Trajectory & traj_msg)
{
  ACRT::autoware_auto_planning_msgs::msg::Trajectory output_msg_;
  output_msg_.header = traj_msg.header;
  for (const auto & point : traj_msg.points) {
    AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint pt;
    pt.pose = point.pose;
    pt.longitudinal_velocity_mps = point.longitudinal_velocity_mps;
    pt.lateral_velocity_mps = point.lateral_velocity_mps;
    pt.time_from_start = point.time_from_start;
    pt.acceleration_mps2 = point.acceleration_mps2;
    pt.heading_rate_rps = point.heading_rate_rps;
    pt.front_wheel_angle_rad = point.front_wheel_angle_rad;
    pt.rear_wheel_angle_rad = point.rear_wheel_angle_rad;
    output_msg_.points.push_back(pt);
  }
  return output_msg_;
}

ACRT::autoware_planning_msgs::msg::Trajectory doTrajectory2ACRT(
  const AC_ROS::autoware_planning_msgs::msg::Trajectory & traj_msg)
{
  ACRT::autoware_planning_msgs::msg::Trajectory output_msg_;
  output_msg_.header = traj_msg.header;
  output_msg_.points = traj_msg.points;
  return output_msg_;
}

}  // namespace

//Initialize the runnable instance when it starts
bool Path_optimizer::init() noexcept
{
    auto ret = Path_optimizerBase::init();
    if (!ret)
    {
        ErrorLog("Path_optimizer runnable init failure !");
        return false;
    }
    // init 
    vehicle_info_ = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
    debug_data_ptr_ = std::make_shared<DebugData>();
    conditional_timer_ = std::make_shared<ConditionalTimer>();

    // Get a CSClient instance; 
    acfw::cs::client::CSClient& cs_client = acfw::cs::client::CSClient::instance();

    // Start the client with your parameter file
    acfw::cs::client::ErrorCode result = cs_client.start("conf/autoware_path_optimizer/user_parameters.json");

    if (result == acfw::cs::client::ErrorCode::SUCCESS){
        InfoLog("Path_optimizer cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED){
        InfoLog("Path_optimizer cs is already");
    }
    else{
        WarnLog("Path_optimizer cs init fail : %d", (int)result);
    }

    {  // parameters

        // parameter for option
        enable_outside_drivable_area_stop_ = 
          cs_client.get({PathOptimizer, "option_enable_outside_drivable_area_stop"});
        std::cout << "Path_optimizer::init():enable_outside_drivable_area_stop_ " << enable_outside_drivable_area_stop_ << std::endl;
        enable_skip_optimization_ = 
          cs_client.get({PathOptimizer, "option_enable_skip_optimization"});
        enable_reset_prev_optimization_ = 
          cs_client.get({PathOptimizer, "option_enable_reset_prev_optimization"});
        use_footprint_polygon_for_outside_drivable_area_check_ = 
          cs_client.get({PathOptimizer, "option_use_footprint_polygon_for_outside_drivable_area_check"});

        // parameter for debug marker
        enable_pub_debug_marker_ = 
          cs_client.get({PathOptimizer, "option_debug_enable_pub_debug_marker"});
        enable_pub_extra_debug_marker_ = 
          cs_client.get({PathOptimizer, "option_debug_enable_pub_extra_debug_marker"});

        // parameter for debug info
        enable_debug_info_ = 
          cs_client.get({PathOptimizer, "option_debug_enable_debug_info"});

        vehicle_stop_margin_outside_drivable_area_ = 
          cs_client.get({PathOptimizer, "common_vehicle_stop_margin_outside_drivable_area"});

        // parameters for ego nearest search
        ego_nearest_param_ = EgoNearestParam(cs_client);

        // parameters for trajectory
        traj_param_ = TrajectoryParam(cs_client);

        // Diagnostics
        {
        if (!updater_.init())
        {
            ErrorLog("Path_optimizer updater_ init failure !");
            return false;
        }
        updater_.setHardwareID("path_optimizer");
        updater_.add(
            "path_optimizer_emergency_stop", this, &Path_optimizer::onCheckPathOptimizationValid);
        }
    }

    time_keeper_ = std::make_shared<autoware_utils::TimeKeeper>(&m_debug_processing_time_detail_pub_Provider);
    // create core algorithm pointers with parameter declaration
    replan_checker_ptr_ = std::make_shared<ReplanChecker>(cs_client,ego_nearest_param_);
    // 添加domain_id参数
    auto configModule = getModule<module::ConfigurationModule>();
    auto parameters_ = configModule->parameters();

    std::string err;
    auto res = acfw::rte::utils::Json::parse(parameters_, err);
    if (!err.empty())
    {
        ErrorLog("parameters_: parse error: %s", err.c_str());
        return false;
    }
    auto domain_params = res["domain"];
    int domain_id = 0;
    if (domain_params.isNull()) {
      ErrorLog("parameters_: domain is null. Using domain_id 0");
    }
    else
    {
      domain_id = static_cast<int>(domain_params.numberValue());
      InfoLog("Using domain_id: %ld", domain_id);
    }

    mpt_optimizer_ptr_ = startModule<MPTOptimizer>(enable_debug_info_, ego_nearest_param_, 
        vehicle_info_, traj_param_, debug_data_ptr_,time_keeper_, cs_client, domain_id);

    // reset planners
    // NOTE: This function must be called after core algorithms (e.g. mpt_optimizer_) have been
    // initialized.
    initializePlanning();

    // set parameter callback
    // NOTE: This function must be called after core algorithms (e.g. mpt_optimizer_) have been
    // initialized.
    Spaces targetSpaces = {PathOptimizer}; // space name -> PathOptimizer
    DataIds targetIds = {}; // all data name
    SubscribeId subId = cs_client.subscribe(targetSpaces, targetIds, 
                              [this](const CSValues& changedValues) {this->onParam(changedValues);}
    );

    if (subId != INVALID_SUBSCRIBE_ID){
        // InfoLog("Successfully subscribed with ID: %d", subId);
        std::cout << "Successfully subscribed with ID: " << subId << std::endl;
    }
    std::cout << "Path_optimizer::init() OK " << std::endl;
    // logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
    // published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
    return true;
}

bool Path_optimizer::onParam(const CSValues& changedValues)
{
  std::cout << "Path_optimizer::onParam():changedValues.size() " << (int)changedValues.size() << std::endl;
  for (const auto& value : changedValues){
    if (value.hasId()){
        std::cout << "Parameter changed: " << value.getSpace() << "." << value.getKey() << std::endl;
        // parameters for option
        if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_enable_outside_drivable_area_stop"){
            bool get_value_ = value.getBool(enable_outside_drivable_area_stop_);
        }
        else if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_enable_skip_optimization"){
            bool get_value_ = value.getBool(enable_skip_optimization_);
        }
        else if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_enable_reset_prev_optimization"){
            bool get_value_ = value.getBool(enable_reset_prev_optimization_);
        }
        else if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_use_footprint_polygon_for_outside_drivable_area_check"){ 
            bool get_value_ = value.getBool(use_footprint_polygon_for_outside_drivable_area_check_);
        }

        // parameters for debug marker
        if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_debug_enable_pub_debug_marker"){
            bool get_value_ = value.getBool(enable_pub_debug_marker_);
        }
        else if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_debug_enable_pub_extra_debug_marker"){
            bool get_value_ = value.getBool(enable_pub_extra_debug_marker_);
        }

        // parameters for debug info
        if (value.getSpace() == PathOptimizer 
          && value.getKey() == "option_debug_enable_debug_info"){
            bool get_value_ = value.getBool(enable_debug_info_);
        }

        if (value.getSpace() == PathOptimizer 
          && value.getKey() == "common_vehicle_stop_margin_outside_drivable_area"){
            bool get_value_ = value.getDouble(vehicle_stop_margin_outside_drivable_area_);
        }
      // parameters for ego nearest search
      ego_nearest_param_.onParam(value);

      // parameters for trajectory
      traj_param_.onParam(value);

      // parameters for core algorithms
      replan_checker_ptr_->onParam(value);
      mpt_optimizer_ptr_->onParam(value);
    }
  }
  // reset planners
  initializePlanning();
  return true;
}

void Path_optimizer::initializePlanning()
{
  DebugLog("Initialize planning");

  mpt_optimizer_ptr_->initialize(enable_debug_info_, traj_param_);

  resetPreviousData();
}

void Path_optimizer::resetPreviousData()
{
  mpt_optimizer_ptr_->resetPreviousData();
}

void Path_optimizer::onPath(const std::shared_ptr<Path> path_ptr)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  stop_watch_.tic();

  // check if input path is valid
  if (!checkInputPath(*path_ptr)) {
    return;
  }

  // check if ego's odometry is valid
  const auto ego_odom_ptr = ego_odom_sub_ptr_;
  if (!ego_odom_ptr) {
    InfoLogThrottle(5000, "Waiting for ego pose and twist.");
    return;
  }

  // 0. return if path is backward
  // TODO(murooka): support backward path
  const auto is_driving_forward = driving_direction_checker_.isDrivingForward(path_ptr->points);
  if (!is_driving_forward) {
    WarnLogThrottle(5000, "Backward path is NOT supported. Just converting path to trajectory");

    const auto traj_points = trajectory_utils::convertToTrajectoryPoints(path_ptr->points);
    const auto output_traj_msg =
      autoware::motion_utils::convertToTrajectory(traj_points, path_ptr->header);

    auto output_traj_msg_acrt = doTrajectory2ACRT(output_traj_msg);
    m_traj_pub_Provider.sendEvent(&output_traj_msg_acrt);  

    auto output_traj_msg_galactic_acrt = doTrajectoryGalactic2ACRT(output_traj_msg);
    m_traj_galactic_pub_Provider.sendEvent(&output_traj_msg_galactic_acrt);
    // published_time_publisher_->publish_if_subscribed(traj_pub_, output_traj_msg.header.stamp);
    return;
  }

  // 1. create planner data
  const auto planner_data = createPlannerData(*path_ptr, ego_odom_ptr);

  // 2. generate optimized trajectory
  const auto optimized_traj_points = generateOptimizedTrajectory(planner_data);

  // 3. extend trajectory to connect the optimized trajectory and the following path smoothly
  auto full_traj_points = extendTrajectory(planner_data.traj_points, optimized_traj_points);

  // 4. set zero velocity after stop point
  setZeroVelocityAfterStopPoint(full_traj_points);

  // 5. publish debug data
  publishDebugData(planner_data.header);
  updater_.force_update();

  // publish calculation_time
  // NOTE: This function must be called after measuring onPath calculation time
  auto calc_time_data = createFloat64Stamped(migration_utils::getTimeStampNow(), stop_watch_.toc());
  ACRT::autoware_internal_debug_msgs::msg::Float64Stamped calc_time_pub_;
  calc_time_pub_.stamp = calc_time_data.stamp;
  calc_time_pub_.data = calc_time_data.data;
  m_debug_calculation_time_float_pub_Provider.sendEvent(&calc_time_pub_);

  const auto output_traj_msg =
    autoware::motion_utils::convertToTrajectory(full_traj_points, path_ptr->header);

  auto output_traj_msg_acrt = doTrajectory2ACRT(output_traj_msg);
  m_traj_pub_Provider.sendEvent(&output_traj_msg_acrt);  

  auto output_traj_msg_galactic_acrt = doTrajectoryGalactic2ACRT(output_traj_msg);
  m_traj_galactic_pub_Provider.sendEvent(&output_traj_msg_galactic_acrt);
  // published_time_publisher_->publish_if_subscribed(traj_pub_, output_traj_msg.header.stamp);
}

bool Path_optimizer::checkInputPath(const Path & path) const
{
  if (path.points.size() < 2) {
    InfoLogThrottle(5000, "Path points size is less than 1.");
    return false;
  }

  if (path.left_bound.empty() || path.right_bound.empty()) {
    InfoLogThrottle(5000, "Left or right bound in path is empty.");
    return false;
  }

  return true;
}

void Path_optimizer::onCheckPathOptimizationValid(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (is_optimization_failed_) {
    const std::string error_msg =
      "[Path Optimizer]: Emergency Brake due to prolonged MPT Optimizer failure";
    const auto diag_level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
    stat.summary(diag_level, error_msg);
  } else {
    const std::string error_msg = "[Path Optimizer]: MPT Optimizer successful";
    const auto diag_level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK;
    stat.summary(diag_level, error_msg);
  }
}

PlannerData Path_optimizer::createPlannerData(
  const Path & path, const std::shared_ptr<Odometry> ego_odom_ptr) const
{
  // create planner data
  PlannerData planner_data;
  planner_data.header = path.header;
  planner_data.traj_points = trajectory_utils::convertToTrajectoryPoints(path.points);
  planner_data.left_bound = path.left_bound;
  planner_data.right_bound = path.right_bound;
  planner_data.ego_pose = ego_odom_ptr->pose.pose;
  planner_data.ego_vel = ego_odom_ptr->twist.twist.linear.x;

  debug_data_ptr_->ego_pose = planner_data.ego_pose;
  return planner_data;
}

std::vector<TrajectoryPoint> Path_optimizer::generateOptimizedTrajectory(
  const PlannerData & planner_data)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // 1. calculate trajectory with MPT
  //    NOTE: This function may return previously optimized trajectory points.
  //          Also, velocity on some points will not be updated for a logic purpose.
  auto optimized_traj_points = optimizeTrajectory(planner_data);

  // 2. insert zero velocity when trajectory is over drivable area
  insertZeroVelocityOutsideDrivableArea(planner_data, optimized_traj_points);

  // 3. publish debug marker
  publishDebugMarkerOfOptimization(optimized_traj_points);

  return optimized_traj_points;
}

std::vector<TrajectoryPoint> Path_optimizer::optimizeTrajectory(const PlannerData & planner_data)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  is_optimization_failed_ = false;
  const auto & p = planner_data;

  // 1. check if replan (= optimization) is required
  const bool is_replan_required = [&]() {
    const bool reset_prev_optimization = replan_checker_ptr_->isResetRequired(planner_data);
    if (enable_reset_prev_optimization_ || reset_prev_optimization) {
      // NOTE: always replan when resetting previous optimization
      resetPreviousData();
      return true;
    }
    // check replan when not resetting previous optimization
    return replan_checker_ptr_->isReplanRequired(planner_data, migration_utils::getTimeStampNow());
  }();
  replan_checker_ptr_->updateData(planner_data, is_replan_required, migration_utils::getTimeStampNow());
  if (!is_replan_required) {
    return getPrevOptimizedTrajectory(p.traj_points);
  }

  if (enable_skip_optimization_) {
    return p.traj_points;
  }

  // 2. make trajectory kinematically-feasible and collision-free (= inside the drivable area)
  //    with model predictive trajectory
  const auto mpt_traj = mpt_optimizer_ptr_->optimizeTrajectory(planner_data);

  // const bool optimized_traj_failed = !static_cast<bool>(mpt_traj);

  // conditional_timer_->update(optimized_traj_failed);

  const double elapsed_time = conditional_timer_->getElapsedTime().count();
  const bool elapsed_time_over_three_seconds = (elapsed_time > 3.0);

  // 这句有点问题， 当MPT优化失败但没有超时时，将执行std::move(*mpt_traj)。但是当mpt_traj是std::nullopt时，它将导致未定义的行为，会不断拷贝
  // 这段回退策略代码在失败路径下的深拷贝行为触发了std::bad_alloc，从而直接导致节点异常死亡
  // auto optimized_traj_points = 
  //   optimized_traj_failed && elapsed_time_over_three_seconds ? p.traj_points : std::move(*mpt_traj);

  auto optimized_traj_points = [&](){
    if(mpt_traj){
      return std::move(*mpt_traj);
    }
    if(elapsed_time_over_three_seconds){
      return p.traj_points;
    }
    return getPrevOptimizedTrajectory(p.traj_points);
  }();

  const bool optimized_traj_failed = !static_cast<bool>(mpt_traj);
  conditional_timer_->update(optimized_traj_failed);

  is_optimization_failed_ = optimized_traj_failed && elapsed_time_over_three_seconds;

  // 3. update velocity
  //    NOTE: When optimization failed or is skipped, velocity in trajectory points must
  //          be updated since velocity in input trajectory (path) may change.
  applyInputVelocity(optimized_traj_points, p.traj_points, planner_data.ego_pose);

  return optimized_traj_points;
}

std::vector<TrajectoryPoint> Path_optimizer::getPrevOptimizedTrajectory(
  const std::vector<TrajectoryPoint> & traj_points) const
{
  const auto prev_optimized_traj_points = mpt_optimizer_ptr_->getPrevOptimizedTrajectoryPoints();
  if (prev_optimized_traj_points) {
    return *prev_optimized_traj_points;
  }
  return traj_points;
}

void Path_optimizer::applyInputVelocity(
  std::vector<TrajectoryPoint> & output_traj_points,
  const std::vector<TrajectoryPoint> & input_traj_points,
  const AC_ROS::geometry_msgs::msg::Pose & ego_pose) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // trim to ego-pose
  const size_t ego_seg_idx_output_traj = 
    trajectory_utils::findEgoSegmentIndex(output_traj_points, ego_pose, ego_nearest_param_);
  output_traj_points = autoware::motion_utils::cropBackwardPoints(
    output_traj_points, ego_pose.position, ego_seg_idx_output_traj,
    traj_param_.output_backward_traj_length);

  // crop forward for faster calculation
  const auto forward_cropped_input_traj_points = [&]() {
    const double optimized_traj_length = mpt_optimizer_ptr_->getTrajectoryLength();
    constexpr double margin_traj_length = 10.0;

    const size_t ego_seg_idx =
      trajectory_utils::findEgoSegmentIndex(input_traj_points, ego_pose, ego_nearest_param_);
    const auto cropped_points = autoware::motion_utils::cropForwardPoints(
      input_traj_points, ego_pose.position, ego_seg_idx,
      optimized_traj_length + margin_traj_length);

    if (cropped_points.size() < 2) {
      return input_traj_points;
    }
    return cropped_points;
  }();

  // update velocity
  const auto segment_length_vec = calcSegmentLengthVector(forward_cropped_input_traj_points);
  const double mpt_delta_arc_length = mpt_optimizer_ptr_->getDeltaArcLength();
  size_t input_traj_start_idx = trajectory_utils::findEgoSegmentIndex(
    forward_cropped_input_traj_points, output_traj_points.front().pose, ego_nearest_param_);
  for (size_t i = 0; i < output_traj_points.size(); i++) {
    // NOTE: input_traj_start/end_idx is calculated for efficient index calculation
    const size_t input_traj_end_idx = [&]() {
      double sum_segment_length = 0.0;
      for (size_t j = input_traj_start_idx + 1; j < segment_length_vec.size(); ++j) {
        sum_segment_length += segment_length_vec.at(j);
        if (mpt_delta_arc_length < sum_segment_length) {
          return j + 1;
        }
      }
      return forward_cropped_input_traj_points.size() - 1;
    }();

    const auto nearest_traj_point = [&]() {
      if (input_traj_start_idx == input_traj_end_idx) {
        return forward_cropped_input_traj_points.at(input_traj_start_idx);
      }

      // crop forward and backward for efficient calculation
      const auto cropped_input_traj_points = std::vector<TrajectoryPoint>{
        forward_cropped_input_traj_points.begin() + input_traj_start_idx,
        forward_cropped_input_traj_points.begin() + input_traj_end_idx + 1};
      assert(2 <= cropped_input_traj_points.size());

      const size_t nearest_seg_idx = trajectory_utils::findEgoSegmentIndex(
        cropped_input_traj_points, output_traj_points.at(i).pose, ego_nearest_param_);
      input_traj_start_idx += nearest_seg_idx;

      return cropped_input_traj_points.at(nearest_seg_idx);
    }();

    // calculate velocity with zero order hold
    output_traj_points.at(i).longitudinal_velocity_mps =
      nearest_traj_point.longitudinal_velocity_mps;
  }

  // insert stop point explicitly
  const auto stop_idx =
    autoware::motion_utils::searchZeroVelocityIndex(forward_cropped_input_traj_points);
  if (stop_idx) {
    const auto & input_stop_pose = forward_cropped_input_traj_points.at(stop_idx.value()).pose;
    // NOTE: autoware::motion_utils::findNearestSegmentIndex is used instead of
    // trajectory_utils::findEgoSegmentIndex
    //       for the case where input_traj_points is much longer than output_traj_points, and the
    //       former has a stop point but the latter will not have.
    const auto stop_seg_idx = autoware::motion_utils::findNearestSegmentIndex(
      output_traj_points, input_stop_pose, ego_nearest_param_.dist_threshold,
      ego_nearest_param_.yaw_threshold);

    // calculate and insert stop pose on output trajectory
    const bool is_stop_point_inside_trajectory = [&]() {
      if (!stop_seg_idx) {
        return false;
      }
      if (*stop_seg_idx == output_traj_points.size() - 2) {
        const double signed_projected_length_to_segment =
          autoware::motion_utils::calcLongitudinalOffsetToSegment(
            output_traj_points, *stop_seg_idx, input_stop_pose.position);
        const double segment_length = autoware::motion_utils::calcSignedArcLength(
          output_traj_points, *stop_seg_idx, *stop_seg_idx + 1);
        if (segment_length < signed_projected_length_to_segment) {
          // NOTE: input_stop_pose is outside output_traj_points.
          return false;
        }
      }
      return true;
    }();
    if (is_stop_point_inside_trajectory) {
      trajectory_utils::insertStopPoint(output_traj_points, input_stop_pose, *stop_seg_idx);
    }
  }
}

void Path_optimizer::insertZeroVelocityOutsideDrivableArea(
  const PlannerData & planner_data, std::vector<TrajectoryPoint> & optimized_traj_points)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (optimized_traj_points.empty()) {
    return;
  }

  // 1. calculate ego_index nearest to optimized_traj_points
  const size_t ego_idx = trajectory_utils::findEgoIndex(
    optimized_traj_points, planner_data.ego_pose, ego_nearest_param_);

  // 2. calculate an end point to check being outside the drivable area
  // NOTE: Some terminal trajectory points tend to be outside the drivable area when
  //       they have high curvature.
  //       Therefore, these points should be ignored to check if being outside the drivable area
  constexpr int num_points_ignore_drivable_area = 5;
  const int end_idx = std::min(
    static_cast<int>(optimized_traj_points.size()) - 1,
    mpt_optimizer_ptr_->getNumberOfPoints() - num_points_ignore_drivable_area);

  // 3. assign zero velocity to the first point being outside the drivable area
  const auto first_outside_idx = [&]() -> std::optional<size_t> {
    for (size_t i = ego_idx; i < static_cast<size_t>(end_idx); ++i) {
      const auto & traj_point = optimized_traj_points.at(i);

      // check if the footprint is outside the drivable area
      const bool is_outside = autoware::path_optimizer::geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
        traj_point.pose, planner_data.left_bound, planner_data.right_bound, vehicle_info_,
        use_footprint_polygon_for_outside_drivable_area_check_);

      if (is_outside) {
        return i;
      }
    }
    return std::nullopt;
  }();

  if (first_outside_idx) {
    debug_data_ptr_->stop_pose_by_drivable_area = optimized_traj_points.at(*first_outside_idx).pose;
    const auto stop_idx = [&]() {
      const auto dist =
        autoware::motion_utils::calcSignedArcLength(optimized_traj_points, 0, *first_outside_idx);
      const auto dist_with_margin = dist - vehicle_stop_margin_outside_drivable_area_;
      const auto first_outside_idx_with_margin =
        autoware::motion_utils::insertTargetPoint(0, dist_with_margin, optimized_traj_points);
      if (first_outside_idx_with_margin) {
        return *first_outside_idx_with_margin;
      }
      return *first_outside_idx;
    }();

    publishVirtualWall(optimized_traj_points.at(stop_idx).pose);

    if (enable_outside_drivable_area_stop_) {
      for (size_t i = stop_idx; i < optimized_traj_points.size(); ++i) {
        optimized_traj_points.at(i).longitudinal_velocity_mps = 0.0;
      }
    }
  } else {
    debug_data_ptr_->stop_pose_by_drivable_area = std::nullopt;
  }
}

void Path_optimizer::publishVirtualWall(const AC_ROS::geometry_msgs::msg::Pose & stop_pose)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  auto virtual_wall_marker = autoware::motion_utils::createStopVirtualWallMarker(
    stop_pose, "outside drivable area", migration_utils::getTimeStampNow(), 0, vehicle_info_.max_longitudinal_offset_m);
  if (!enable_outside_drivable_area_stop_) {
    virtual_wall_marker.markers.front().color =
      autoware_utils::create_marker_color(0.0, 1.0, 0.0, 0.5);
  }

  ACRT::visualization_msgs::msg::MarkerArray virtual_wall_marker_;
  virtual_wall_marker_.markers = virtual_wall_marker.markers;
  m_virtual_wall_pub_Provider.sendEvent(&virtual_wall_marker_);
}

void Path_optimizer::publishDebugMarkerOfOptimization(
  const std::vector<TrajectoryPoint> & traj_points)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (!enable_pub_debug_marker_) {
    return;
  }

  // debug marker
  time_keeper_->start_track("getDebugMarker");
  const auto debug_marker =
    getDebugMarker(*debug_data_ptr_, traj_points, vehicle_info_, enable_pub_extra_debug_marker_);
  time_keeper_->end_track("getDebugMarker");

  time_keeper_->start_track("publishDebugMarker");
  ACRT::visualization_msgs::msg::MarkerArray debug_marker_;  
  debug_marker_.markers = debug_marker.markers;
  m_debug_markers_pub_Provider.sendEvent(&debug_marker_);
  time_keeper_->end_track("publishDebugMarker");
}

std::vector<TrajectoryPoint> Path_optimizer::extendTrajectory(
  const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<TrajectoryPoint> & optimized_traj_points) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const auto & joint_start_pose = optimized_traj_points.back().pose;

  // calculate end idx of optimized points on path points
  const size_t joint_start_traj_seg_idx =
    trajectory_utils::findEgoSegmentIndex(traj_points, joint_start_pose, ego_nearest_param_);

  // crop trajectory for extension
  constexpr double joint_traj_max_length_for_smoothing = 15.0;
  constexpr double joint_traj_min_length_for_smoothing = 5.0;
  const auto joint_end_traj_point_idx = trajectory_utils::getPointIndexAfter(
    traj_points, joint_start_pose.position, joint_start_traj_seg_idx,
    joint_traj_max_length_for_smoothing, joint_traj_min_length_for_smoothing);
  if (!joint_end_traj_point_idx) {
    return trajectory_utils::resampleTrajectoryPoints(
      optimized_traj_points, traj_param_.output_delta_arc_length);
  }

  // calculate full trajectory points
  const auto full_traj_points = [&]() {
    auto extended_traj_points = std::vector<TrajectoryPoint>{
      traj_points.begin() + *joint_end_traj_point_idx, traj_points.end()};

    if (!extended_traj_points.empty() && !optimized_traj_points.empty()) {
      // NOTE: Without this code, if optimized_traj_points's back is non zero velocity and
      // extended_traj_points' front
      //       is zero velocity, the zero velocity will be inserted in the whole joint trajectory.
      //       The input stop point will be inserted explicitly in the latter part.
      extended_traj_points.front().longitudinal_velocity_mps =
        optimized_traj_points.back().longitudinal_velocity_mps;
    }
    return concatVectors(optimized_traj_points, extended_traj_points);
  }();

  // resample trajectory points
  auto resampled_traj_points = trajectory_utils::resampleTrajectoryPoints(
    full_traj_points, traj_param_.output_delta_arc_length);

  // update stop velocity on joint
  for (size_t i = joint_start_traj_seg_idx + 1; i <= *joint_end_traj_point_idx; ++i) {
    if (hasZeroVelocity(traj_points.at(i))) {
      if (i != 0 && !hasZeroVelocity(traj_points.at(i - 1))) {
        // Here is when current point is 0 velocity, but previous point is not 0 velocity.
        const auto & input_stop_pose = traj_points.at(i).pose;
        const size_t stop_seg_idx = trajectory_utils::findEgoSegmentIndex(
          resampled_traj_points, input_stop_pose, ego_nearest_param_);

        // calculate and insert stop pose on output trajectory
        trajectory_utils::insertStopPoint(resampled_traj_points, input_stop_pose, stop_seg_idx);
      }
    }
  }

  // debug_data_ptr_->extended_traj_points =
  //   extended_traj_points ? *extended_traj_points : std::vector<TrajectoryPoint>();
  return resampled_traj_points;
}

void Path_optimizer::publishDebugData(const Header & header)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // publish trajectories
  const auto debug_extended_traj =
    autoware::motion_utils::convertToTrajectory(debug_data_ptr_->extended_traj_points, header);
  ACRT::autoware_planning_msgs::msg::Trajectory debug_extended_traj_;
  debug_extended_traj_.header = debug_extended_traj.header;
  debug_extended_traj_.points = debug_extended_traj.points;
  m_debug_extended_traj_pub_Provider.sendEvent(&debug_extended_traj_);
}
//Export the runnable(Path_optimizer) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Path_optimizer)


}
}
