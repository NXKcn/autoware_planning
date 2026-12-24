#include "elastic_band_smoother.h"
#include "autoware/interpolation/spline_interpolation_points_2d.h"
#include "autoware/motion_utils/trajectory/conversion.h"
#include "autoware/path_smoother/utils/geometry_utils.h"
#include "autoware/path_smoother/utils/trajectory_utils.h"
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include "acfw/rte/services/Logger.h"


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
    
    ACRT::autoware_internal_debug_msgs::msg::StringStamped createStringStamped(const Time & now, const std::string & data)
    {
      ACRT::autoware_internal_debug_msgs::msg::StringStamped msg;
      msg.stamp = now;
      msg.data = data;
      return msg;
    }
    
    ACRT::autoware_internal_debug_msgs::msg::Float64Stamped createFloat64Stamped(const Time & now, const float & data)
    {
      ACRT::autoware_internal_debug_msgs::msg::Float64Stamped msg;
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

    ACRT::autoware_planning_msgs::msg::Trajectory doTrajectory2ACRT(
        const AC_ROS::autoware_planning_msgs::msg::Trajectory & traj_msg)
    {
        ACRT::autoware_planning_msgs::msg::Trajectory output_msg_;
        output_msg_.header = traj_msg.header;
        output_msg_.points = traj_msg.points;
        return output_msg_;
    }

    ACRT::autoware_planning_msgs::msg::Path doPath2ACRT(
        const AC_ROS::autoware_planning_msgs::msg::Path & path_msg)
    {
        ACRT::autoware_planning_msgs::msg::Path output_msg_;
        output_msg_.header = path_msg.header;
        output_msg_.points = path_msg.points;
        output_msg_.left_bound = path_msg.left_bound;
        output_msg_.right_bound = path_msg.right_bound;
        return output_msg_;
    }
}  // namespace

//Initialize the runnable instance when it starts
bool Elastic_band_smoother::init() noexcept
{
    auto ret = Elastic_band_smootherBase::init();
    if (!ret)
    {
        ErrorLog("Elastic_band_smoother runnable init failure !");
        return false;
    }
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

    // Get a CSClient instance; 
    acfw::cs::client::CSClient& cs_client = acfw::cs::client::CSClient::instance();

    // Start the client with your parameter file
    acfw::cs::client::ErrorCode result = cs_client.start("conf/user_parameters.json");

    if (result == acfw::cs::client::ErrorCode::SUCCESS){
        InfoLog("Elastic_band_smoother cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED){
        InfoLog("Elastic_band_smoother cs is already");
    }
    else{
        WarnLog("Elastic_band_smoother cs init fail : %d", (int)result);
    }

    {  // parameters
        // parameters for ego nearest search
        ego_nearest_param_ = EgoNearestParam(cs_client);

        // parameters for trajectory
        common_param_ = CommonParam(cs_client);
    }

    time_keeper_ptr_ = std::make_shared<autoware::path_smoother::TimeKeeper>();
    eb_path_smoother_ptr_ = startModule<EBPathSmoother>(
        enable_debug_info_, ego_nearest_param_, common_param_, time_keeper_ptr_, cs_client, domain_id);
    replan_checker_ptr_ = std::make_shared<ReplanChecker>(cs_client, ego_nearest_param_);
    
    // reset planners
    initializePlanning();

        // set parameter callback
    // NOTE: This function must be called after core algorithms (e.g. mpt_optimizer_) have been
    // initialized.
    Spaces targetSpaces = {PathSmoother}; // space name -> PathSmoother
    DataIds targetIds = {}; // all data name
    SubscribeId subId = cs_client.subscribe(targetSpaces, targetIds, 
                              [this](const CSValues& changedValues) {this->onParam(changedValues);}
    );

    if (subId != INVALID_SUBSCRIBE_ID){
        // InfoLog("Successfully subscribed with ID: %d", subId);
        std::cout << "Successfully subscribed with ID: " << subId << std::endl;
    }
    std::cout << "Elastic_band_smoother::init() OK " << std::endl;
    return true;
}

bool Elastic_band_smoother::onParam(
    const CSValues& changedValues)
{
    for (const auto& value : changedValues){
        // parameters for ego nearest search
        ego_nearest_param_.onParam(value);
    
        // parameters for trajectory
        common_param_.onParam(value);
    
        // parameters for core algorithms
        eb_path_smoother_ptr_->onParam(value);
        replan_checker_ptr_->onParam(value);
    }
    // reset planners
    initializePlanning();
    return true;
}
  
void Elastic_band_smoother::initializePlanning()
{
    DebugLog("Initialize planning");
  
    eb_path_smoother_ptr_->initialize(false, common_param_);
    resetPreviousData();
}
  
void Elastic_band_smoother::resetPreviousData()
{
    eb_path_smoother_ptr_->resetPreviousData();
  
    prev_optimized_traj_points_ptr_ = nullptr;
}
  
void Elastic_band_smoother::onPath(const std::shared_ptr<Path> path_ptr)
{
    time_keeper_ptr_->init();
    time_keeper_ptr_->tic(__func__);
  
    // check if data is ready and valid
    // const auto ego_state_ptr = odom_sub_.take_data();
    if (!isDataReady(*path_ptr, ego_state_ptr)) {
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
      auto output_path_msg_acrt = doPath2ACRT(*path_ptr);
      m_path_pub_Provider.sendEvent(&output_path_msg_acrt);  

      return;
    }
  
    const auto input_traj_points = trajectory_utils::convertToTrajectoryPoints(path_ptr->points);
  
    // 1. calculate trajectory with Elastic Band
    // 1.a check if replan (= optimization) is required
    PlannerData planner_data(
      input_traj_points, ego_state_ptr->pose.pose, ego_state_ptr->twist.twist.linear.x);
    const bool is_replan_required = [&]() {
      if (replan_checker_ptr_->isResetRequired(planner_data)) {
        // NOTE: always replan when resetting previous optimization
        resetPreviousData();
        return true;
      }
      // check replan when not resetting previous optimization
      return !prev_optimized_traj_points_ptr_ ||
             replan_checker_ptr_->isReplanRequired(planner_data, getTimeStampNow());
    }();
    replan_checker_ptr_->updateData(planner_data, is_replan_required, getTimeStampNow());
    time_keeper_ptr_->tic(__func__);
    auto smoothed_traj_points = is_replan_required ? eb_path_smoother_ptr_->smoothTrajectory(
                                                       input_traj_points, ego_state_ptr->pose.pose)
                                                   : *prev_optimized_traj_points_ptr_;
    time_keeper_ptr_->toc(__func__, "    ");
  
    prev_optimized_traj_points_ptr_ =
      std::make_shared<std::vector<TrajectoryPoint>>(smoothed_traj_points);
  
    // 2. update velocity
    applyInputVelocity(smoothed_traj_points, input_traj_points, ego_state_ptr->pose.pose);
  
    // 3. extend trajectory to connect the optimized trajectory and the following path smoothly
    auto full_traj_points = extendTrajectory(input_traj_points, smoothed_traj_points);
  
    // 4. set zero velocity after stop point
    setZeroVelocityAfterStopPoint(full_traj_points);
  
    time_keeper_ptr_->toc(__func__, "");
    *time_keeper_ptr_ << "========================================";
    time_keeper_ptr_->endLine();
  
    // publish calculation_time
    // NOTE: This function must be called after measuring onPath calculation time

    auto calculation_time_msg = createStringStamped(getTimeStampNow(), time_keeper_ptr_->getLog());
    m_debug_calculation_time_str_pub_Provider.sendEvent(&calculation_time_msg);
    auto calculation_time_float_msg = createFloat64Stamped(getTimeStampNow(), time_keeper_ptr_->getAccumulatedTime());
    m_debug_calculation_time_float_pub_Provider.sendEvent(&calculation_time_float_msg);
  
    const auto output_traj_msg =
      autoware::motion_utils::convertToTrajectory(full_traj_points, path_ptr->header);
    auto output_traj_msg_acrt = doTrajectory2ACRT(output_traj_msg);
    m_traj_pub_Provider.sendEvent(&output_traj_msg_acrt);  
    const auto output_path_msg = trajectory_utils::create_path(*path_ptr, full_traj_points);
    auto output_path_msg_acrt = doPath2ACRT(output_path_msg);
    m_path_pub_Provider.sendEvent(&output_path_msg_acrt);  
}
  
bool Elastic_band_smoother::isDataReady(
    const Path & path, const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> ego_state_ptr) const
{
    if (!ego_state_ptr) {
      InfoLogThrottle(5000, "Waiting for ego pose and twist.");
      return false;
    }
  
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
  
void Elastic_band_smoother::applyInputVelocity(
    std::vector<TrajectoryPoint> & output_traj_points,
    const std::vector<TrajectoryPoint> & input_traj_points,
    const AC_ROS::geometry_msgs::msg::Pose & ego_pose) const
{
    time_keeper_ptr_->tic(__func__);
  
    // crop forward for faster calculation
    const double output_traj_length = autoware::motion_utils::calcArcLength(output_traj_points);
    constexpr double margin_traj_length = 10.0;
    const auto forward_cropped_input_traj_points = [&]() {
      const size_t ego_seg_idx =
        trajectory_utils::findEgoSegmentIndex(input_traj_points, ego_pose, ego_nearest_param_);
      return autoware::motion_utils::cropForwardPoints(
        input_traj_points, ego_pose.position, ego_seg_idx, output_traj_length + margin_traj_length);
    }();
  
    // update velocity
    size_t input_traj_start_idx = 0;
    for (size_t i = 0; i < output_traj_points.size(); i++) {
      // crop backward for efficient calculation
      const auto cropped_input_traj_points = std::vector<TrajectoryPoint>{
        forward_cropped_input_traj_points.begin() + input_traj_start_idx,
        forward_cropped_input_traj_points.end()};
  
      const size_t nearest_seg_idx = trajectory_utils::findEgoSegmentIndex(
        cropped_input_traj_points, output_traj_points.at(i).pose, ego_nearest_param_);
      input_traj_start_idx = nearest_seg_idx;
  
      // calculate velocity with zero order hold
      const double velocity = cropped_input_traj_points.at(nearest_seg_idx).longitudinal_velocity_mps;
      output_traj_points.at(i).longitudinal_velocity_mps = velocity;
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
  
    time_keeper_ptr_->toc(__func__, "    ");
}
  
std::vector<TrajectoryPoint> Elastic_band_smoother::extendTrajectory(
    const std::vector<TrajectoryPoint> & traj_points,
    const std::vector<TrajectoryPoint> & optimized_traj_points) const
{
    time_keeper_ptr_->tic(__func__);
  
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
        optimized_traj_points, common_param_.output_delta_arc_length);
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
      full_traj_points, common_param_.output_delta_arc_length);
  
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
  
    time_keeper_ptr_->toc(__func__, "  ");
    return resampled_traj_points;
}
//Export the runnable(Elastic_band_smoother) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Elastic_band_smoother)


}
}