#include "obstacle_velocity_limiter.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/utils/Json.h"

#include "obstacle_velocity_limiter_utils.h"

#include "debug.h"
#include "forward_projection.h"
#include "map_utils.h"
#include "obstacle_velocity_limiter.h"
#include "parameters.h"
#include "trajectory_preprocessing.h"
#include "types.h"
#include "polygon_utils.h"

#include <lanelet2_extension/utility/message_conversion.h>
#include <motion_utils/motion_utils.h>

#include <vehicle_info_util/vehicle_info_util.h>
#include <msg_type_convert/msg_type_convert.h>

#include "autoware_auto_planning_msgs.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "tier4_v2x_msgs_ros2_event.h"

#include <boost/assign.hpp>
#include <boost/geometry.hpp>

#include <algorithm>

namespace wch_design
{
namespace planning
{
using motion_utils::calcLateralOffset;
using motion_utils::calcLongitudinalOffsetPose;
using motion_utils::calcLongitudinalOffsetToSegment;
using motion_utils::calcSignedArcLength;
using motion_utils::findFirstNearestIndexWithSoftConstraints;
using motion_utils::findFirstNearestSegmentIndexWithSoftConstraints;

VelocityLimitClearCommand createVelocityLimitClearCommandMsg()
{
  VelocityLimitClearCommand msg;
  msg.stamp = migration_utils::getTimeStampNow();
  msg.sender = "obstacle_velocity_limiter";
  msg.command = true;
  return msg;
}

TrajectoryPoint getExtendTrajectoryPoint(
  const double extend_distance, const TrajectoryPoint & goal_point)
{
  transform_frame_ac::tf2::Transform map2goal;
  transform_frame_ac::tf2::fromMsg(goal_point.pose, map2goal);
  transform_frame_ac::tf2::Transform local_extend_point;
  local_extend_point.setOrigin(transform_frame_ac::tf2::Vector3(extend_distance, 0.0, 0.0));
  transform_frame_ac::tf2::Quaternion q;
  q.setRPY(0, 0, 0);
  local_extend_point.setRotation(q);
  const auto map2extend_point = map2goal * local_extend_point;
  Pose extend_pose;
  transform_frame_ac::tf2::toMsg(map2extend_point, extend_pose);
  TrajectoryPoint extend_trajectory_point;
  extend_trajectory_point.pose = extend_pose;
  extend_trajectory_point.longitudinal_velocity_mps = goal_point.longitudinal_velocity_mps;
  extend_trajectory_point.lateral_velocity_mps = goal_point.lateral_velocity_mps;
  extend_trajectory_point.acceleration_mps2 = goal_point.acceleration_mps2;
  return extend_trajectory_point;
}

Trajectory extendTrajectory(
  const Trajectory & input, const double extend_distance, const double step_length)
{
  Trajectory output = input;

  if (extend_distance < std::numeric_limits<double>::epsilon()) {
    return output;
  }

  const auto goal_point = input.points.back();

  double extend_sum = 0.0;
  while (extend_sum <= (extend_distance - step_length)) {
    const auto extend_trajectory_point = getExtendTrajectoryPoint(extend_sum, goal_point);
    output.points.push_back(extend_trajectory_point);
    extend_sum += step_length;
  }
  const auto extend_trajectory_point = getExtendTrajectoryPoint(extend_distance, goal_point);
  output.points.push_back(extend_trajectory_point);

  return output;
}

// std::string toHexString(const AC_ROS::unique_identifier_msgs::msg::UUID & id)
// {
//   std::stringstream ss;
//   for (auto i = 0; i < 16; ++i) {
//     ss << std::hex << std::setfill('0') << std::setw(2) << +id.uuid[i];
//   }
//   return ss.str();
// }

Pointbg convertPointRosToBoost(const AC_ROS::geometry_msgs::msg::Point & point)
{
    const Pointbg point2d(point.x, point.y);
    return point2d;
}

AC_ROS::geometry_msgs::msg::Vector3 rpyFromQuat(const AC_ROS::geometry_msgs::msg::Quaternion & q)
{
  transform_frame_ac::tf2::Quaternion quat(q.x, q.y, q.z, q.w);
  transform_frame_ac::tf2::Matrix3x3 mat(quat);
  double roll, pitch, yaw;
  mat.getRPY(roll, pitch, yaw);
  AC_ROS::geometry_msgs::msg::Vector3 rpy;
  rpy.x = roll;
  rpy.y = pitch;
  rpy.z = yaw;
  return rpy;
}

Polygon getPolygon(
    const AC_ROS::geometry_msgs::msg::Pose & pose, const AC_ROS::geometry_msgs::msg::Vector3 & size,
    const double center_offset, const double l_margin , const double w_margin)
{
    Polygon obj_poly;
    AC_ROS::geometry_msgs::msg::Vector3 obj_rpy = rpyFromQuat(pose.orientation);

    double l = size.x * std::cos(obj_rpy.y) + l_margin;
    double w = size.y * std::cos(obj_rpy.x) + w_margin;
    double co = center_offset;
    bg::exterior_ring(obj_poly) = boost::assign::list_of<Pointbg>(l / 2.0 + co, w / 2.0)(
        -l / 2.0 + co, w / 2.0)(-l / 2.0 + co, -w / 2.0)(l / 2.0 + co, w / 2.0);

    // rotate polygon
    bg::strategy::transform::rotate_transformer<bg::radian, double, 2, 2> rotate(
        -obj_rpy.z);// original:clockwise rotation
    Polygon rotate_obj_poly;
    bg::transform(obj_poly, rotate_obj_poly, rotate);
    // translate polygon
    bg::strategy::transform::translate_transformer<double, 2, 2> translate(
        pose.position.x, pose.position.y);
    Polygon translate_obj_poly;
    bg::transform(rotate_obj_poly, translate_obj_poly, translate);
    return translate_obj_poly;
}

// std::vector<autoware_auto_planning_msgs::msg::TrajectoryPoint> convertToTrajectoryPointArray(
//   const autoware_auto_planning_msgs::msg::Trajectory & trajectory
// )
// {
//     std::vector<autoware_auto_planning_msgs::msg::TrajectoryPoint> output(trajectory.points.size());
//     std::copy(trajectory.points.begin(), trajectory.points.end(), output.begin());
//     return output;
// }



PredictedPath getHighestConfidencePredictedPath(const PredictedObject & predicted_object)
{
    const auto reliable_path = std::max_element(
        predicted_object.kinematics.predicted_paths.begin(),
        predicted_object.kinematics.predicted_paths.end(),
        [] (const PredictedPath & a, const PredictedPath & b) { return a.confidence < b.confidence; });
    return *reliable_path;
}

Obstacle_velocity_limiter::Obstacle_velocity_limiter(
    acfw::rte::exec::Runnable::RunnableId runnableId,
    std::string runnableConfig)
    : Obstacle_velocity_limiterBase(runnableId, runnableConfig)
{
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Obstacle_velocity_limiter constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Obstacle_velocity_limiter constructor, cs is already");
    }
    else
    {
        WarnLog("Obstacle_velocity_limiter constructor, cs init fail : %d", (int)result);
    }

    vehicle_info = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();

    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "trajectory_preprocessing_start_distance"});
    params_.trajectory_preprocessing_start_distance = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_dynamic_obstacles_buffer"});
    params_.obstacles_dynamic_obstacles_buffer = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_occupancy_grid_threshold"});
    params_.obstacles_occupancy_grid_threshold = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "simulation_distance_method"});
    params_.simulation_distance_method = static_cast<acfw::cs::client::String>(csValue);
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "trajectory_preprocessing_max_length"});
    params_.trajectory_preprocessing_max_length = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "simulation_steering_offset"});
    params_.simulation_steering_offset = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_dynamic_source"});
    params_.obstacles_dynamic_source = static_cast<acfw::cs::client::String>(csValue);
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_filter_envelope"});
    params_.obstacles_filter_envelope = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_static_map_tags"});
    params_.obstacles_static_map_tags = static_cast<acfw::cs::client::StringArray>(csValue);
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_ignore_extra_distance"});
    params_.obstacles_ignore_extra_distance = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_ignore_obstacles_on_path"});
    params_.obstacles_ignore_obstacles_on_path = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "min_ttc"});
    params_.min_ttc = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "trajectory_preprocessing_max_duration"});
    params_.trajectory_preprocessing_max_duration = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_rtree_min_segments"});
    params_.obstacles_rtree_min_segments = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "trajectory_preprocessing_downsample_factor"});
    params_.trajectory_preprocessing_downsample_factor = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "simulation_model"});
    params_.simulation_model = static_cast<acfw::cs::client::String>(csValue);
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_dynamic_obstacles_min_vel"});
    params_.obstacles_dynamic_obstacles_min_vel = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "min_adjusted_velocity"});
    params_.min_adjusted_velocity = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "trajectory_preprocessing_calculate_steering_angles"});
    params_.trajectory_preprocessing_calculate_steering_angles = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "distance_buffer"});
    params_.distance_buffer = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "obstacles_rtree_min_points"});
    params_.obstacles_rtree_min_points = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "max_deceleration"});
    params_.max_deceleration = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "simulation_nb_points"});
    params_.simulation_nb_points = csValue;

    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "max_velocity"});
    params_.max_velocity = csValue;

    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "min_acceleration"});
    params_.min_acceleration = csValue;

    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "min_jerk"});
    params_.min_jerk = csValue;

    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "ignore_distance_min"});
    params_.ignore_distance_min = csValue;

    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "ignore_distance_max"});
    params_.ignore_distance_max = csValue;

    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "distance_1"});
    params_.distance_1 = csValue;

    preprocessing_params_ = PreprocessingParameters(params_);
    projection_params_    = ProjectionParameters(params_);
    obstacle_params_      = ObstacleParameters(params_);
    velocity_params_      = VelocityParameters(params_);

    const auto vehicle_info
        = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
    vehicle_lateral_offset_
        = static_cast<Float>(vehicle_info.max_lateral_offset_m);
    vehicle_front_offset_
        = static_cast<Float>(vehicle_info.max_longitudinal_offset_m);

    projection_params_.wheel_base = vehicle_info.wheel_base_m;
    projection_params_.extra_length
        = vehicle_front_offset_ + params_.distance_buffer;

    acfw::cs::client::SubscribeId subId = acfw::cs::client::CSClient::instance().subscribe(
        {CS_LOADER_SPACE}, {}, [this](const acfw::cs::client::CSValues& changedValues) {
        this->onParameterCallback(changedValues);
    });
    if (subId != acfw::cs::client::INVALID_SUBSCRIBE_ID) 
    {
        std::cout << "Successfully subscribed with ID: " << subId << std::endl;
    }
}

int Obstacle_velocity_limiter::isCommandArray(const ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray* msg)
{
    using namespace AC_ROS::tier4_v2x_msgs::msg;

    if( (!msg->commands.empty()) &&
        (   (msg->commands[0].state == InfrastructureCommand_Constants::PASSING) ||
            (msg->commands[0].state == InfrastructureCommand_Constants::FINALIZING)))
    {
        state = true;
    }
    else
    {
        state = false;
    }

    // std::cout << "11111111111111111111111111111111,state:"<< state <<"\n"; yuyongj, last month * v1.6.1 initial
    return state;
}

// Initialize the runnable instance when it starts
bool Obstacle_velocity_limiter::init() noexcept
{
    // Read domain_id from configuration
    auto configModule = getModule<module::ConfigurationModule>();
    auto parameters_ = configModule->parameters();
    std::string err;
    auto res_json = acfw::rte::utils::Json::parse(parameters_, err);
    auto domain_params = res_json["domain"];
    int domain_id = 0;
    if (domain_params.isNull()) {
        ErrorLog("parameters_: domain is null. Using domain_id 0");
    } else {
        domain_id = static_cast<int>(domain_params.numberValue());
        InfoLog("Using domain_id: %d", domain_id);
    }

    auto ret = Obstacle_velocity_limiterBase::init();
    if (!ret)
    {
        ErrorLog("Obstacle_velocity_limiter runnable init failure !");
        return false;
    }

    transform_listener_
        = startModule<transform_frame_ac::tf2_acos::TransformListener>(domain_id);

    return true;
}

// *** Communication: Trajectory data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onSubTrajectoryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onSubTrajectoryState(ctx, state);
}

// It will be called when the message of the service is received
void Obstacle_velocity_limiter::onSubTrajectoryEvent(const core::ContextInfo&,
    const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    const auto t_start = std::chrono::system_clock::now();
    if (!current_pose_ptr_)
    {
        WarnLogThrottle(1000, "Waiting for current pose!");
        return;
    }
    if (state == true) {  ////state!= PASSING && state!= FINALZING
        WarnLogThrottle(10, "The vehicle is in the right-of-way control");
        return;
    }
    const auto ego_idx = motion_utils::findNearestIndex(
        event->points, current_pose_ptr_->pose);
    // if (!validInputs(ego_idx))
    //     return;
    Trajectory original_traj;
    original_traj.header = event->header;
    original_traj.points = event->points;

    if (preprocessing_params_.calculate_steering_angles)
        calculateSteeringAngles(original_traj, projection_params_.wheel_base);
    velocity_params_.current_ego_velocity = *current_ego_velocity_;
    const auto start_idx                  = calculateStartIndex(
        original_traj, *ego_idx, preprocessing_params_.start_distance);
    const auto end_idx          = calculateEndIndex(original_traj,
        start_idx,
        preprocessing_params_.max_length,
        preprocessing_params_.max_duration);
    Trajectory downsampled_traj = downsampleTrajectory(original_traj,
        start_idx,
        end_idx,
        preprocessing_params_.downsample_factor);

  
    // *****************************************************
    const PredictedObjects & predicted_objects = (!dynamic_obstacles_ptr_) ? PredictedObjects() : *dynamic_obstacles_ptr_;
    // TrajectoryPoints output_trajectory_points = convertToTrajectoryPointArray(original_traj);
    const auto output_trajectory_points = motion_utils::convertToTrajectoryPointArray(original_traj);
    check_width = 25.0;
    // bool is_driving_forward = false;
    // 需要筛选障碍物在道路上
    const auto velocity_limite_rate =
        checkObstacleCollision(output_trajectory_points, predicted_objects, vehicle_info);

    if (!validInputs(ego_idx)) 
    {
        InfoLog("Invalid inputs!");
        return;
    }

    if (velocity_limite_rate != 1) {
        auto velocity_limit = ACRT::tier4_planning_msgs::msg::VelocityLimit::allocate(m_pub_vel_limit_Provider.get());
        velocity_limit->stamp = migration_utils::getTimeStampNow();
        velocity_limit->max_velocity = velocity_limite_rate * params_.max_velocity;
        velocity_limit->use_constraints = false;
        velocity_limit->constraints.min_acceleration = params_.min_acceleration;
        velocity_limit->constraints.min_jerk = params_.min_jerk;
        velocity_limit->sender = "obstacle_velocity_limiter";

        m_pub_vel_limit_Provider->sendEvent(velocity_limit);
        ACRT::tier4_planning_msgs::msg::VelocityLimit::free(velocity_limit, m_pub_vel_limit_Provider.get());

        InfoLog("set velocity limit. velocity:%-6.2f ", velocity_limit->max_velocity);
        need_to_clear_vel_limit_ = true;
    } else {
        if (need_to_clear_vel_limit_) {
        // const auto clear_vel_limit_msg =
        // createVelocityLimitClearCommandMsg(now());
        // pub_clear_vel_limit_->publish(clear_vel_limit_msg);
        auto velocity_limit_clear_command = ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::allocate(m_pub_clear_vel_limit_Provider.get());

        velocity_limit_clear_command->stamp = migration_utils::getTimeStampNow();
        velocity_limit_clear_command->command = true;
        velocity_limit_clear_command->sender = "obstacle_velocity_limiter";

        m_pub_clear_vel_limit_Provider->sendEvent(velocity_limit_clear_command);
        ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::free(velocity_limit_clear_command, m_pub_clear_vel_limit_Provider.get());
        InfoLog("reset velocity limit");
        need_to_clear_vel_limit_ = false;
        }
    }
    // *****************************************************

    ObstacleMasks obstacle_masks;
    obstacle_masks.negative_masks = createPolygonMasks(*dynamic_obstacles_ptr_,
        obstacle_params_.dynamic_obstacles_buffer,
        obstacle_params_.dynamic_obstacles_min_vel);
    if (obstacle_params_.ignore_on_path)
        obstacle_masks.negative_masks.push_back(createTrajectoryFootprint(
            original_traj,
            vehicle_lateral_offset_ + obstacle_params_.ignore_extra_distance));
    const auto projected_linestrings
        = createProjectedLines(downsampled_traj, projection_params_);
    const auto footprint_polygons = createFootprintPolygons(
        projected_linestrings, vehicle_lateral_offset_);
    Obstacles obstacles;
    obstacles.lines = static_map_obstacles_;
    if (obstacle_params_.dynamic_source != ObstacleParameters::STATIC_ONLY)
    {
        if (obstacle_params_.filter_envelope)
            obstacle_masks.positive_mask
                = createEnvelopePolygon(footprint_polygons);

        addSensorObstacles(obstacles,
            *occupancy_grid_ptr_,
            *pointcloud_ptr_,
            obstacle_masks,
            *transform_listener_,
            original_traj.header.frame_id,
            obstacle_params_);
    }
    limitVelocity(downsampled_traj,
        CollisionChecker(obstacles,
            obstacle_params_.rtree_min_points,
            obstacle_params_.rtree_min_segments),
        projected_linestrings,
        footprint_polygons,
        projection_params_,
        velocity_params_);
    auto safe_trajectory         = copyDownsampledVelocity(downsampled_traj,
        original_traj,
        start_idx,
        preprocessing_params_.downsample_factor);
    safe_trajectory.header.stamp = migration_utils::getTimeStampNow();

    auto pub_traj_event
        = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(
            m_pub_trajectory_Provider.get());
    pub_traj_event->header = safe_trajectory.header;
    pub_traj_event->points = safe_trajectory.points;
    m_pub_trajectory_Provider->sendEvent(pub_traj_event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(
        pub_traj_event, m_pub_trajectory_Provider.get());

    const auto t_end   = std::chrono::system_clock::now();
    const auto runtime = std::chrono::duration_cast<std::chrono::microseconds>(
        t_end - t_start);

    auto pub_runtime_event
        = ACRT::std_msgs::msg::Int64::allocate(m_pub_runtime_Provider.get());
    pub_runtime_event->data = runtime.count();
    m_pub_runtime_Provider->sendEvent(pub_runtime_event);
    ACRT::std_msgs::msg::Int64::free(
        pub_runtime_event, m_pub_runtime_Provider.get());

    if (m_pub_debug_markers_Provider->getSubCount() > 0)
    {
        const auto safe_projected_linestrings
            = createProjectedLines(downsampled_traj, projection_params_);
        const auto safe_footprint_polygons = createFootprintPolygons(
            safe_projected_linestrings, vehicle_lateral_offset_);

        AC_ROS::visualization_msgs::msg::MarkerArray debug_markers
            = makeDebugMarkers(obstacles,
                projected_linestrings,
                safe_projected_linestrings,
                footprint_polygons,
                safe_footprint_polygons,
                obstacle_masks,
                occupancy_grid_ptr_->info.origin.position.z);

        auto pub_marker_event
            = ACRT::visualization_msgs::msg::MarkerArray::allocate(
                m_pub_debug_markers_Provider.get());
        pub_marker_event->markers = debug_markers.markers;
        m_pub_debug_markers_Provider->sendEvent(pub_marker_event);
        ACRT::visualization_msgs::msg::MarkerArray::free(
            pub_marker_event, m_pub_debug_markers_Provider.get());
    }
}

double Obstacle_velocity_limiter::checkObstacleCollision(
  const TrajectoryPoints & trajectory,
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects & dynamic_obstacles,
  VehicleInfo & vehicle_info)
{
  // * 得到最近点 planner_data.decimate_trajectory_collision_index

  bool is_driving_forward = true;  ////???

  // std::cout << "111111111111111111111111checkObstacleCollision:" << "\n";

  // int object_id = 0;
  // double traj_yaw;
  std::string now_object_id;

  double min_dist_from_obstacle_to_traj = 200;

  const auto current_time = migration_utils::getTimeStampNow();

  const PredictedObjects & predicted_objects = dynamic_obstacles;

  if (trajectory.size() < 2) {
    InfoLog("checkObstacleCollision: trajectory size < 2");
    return 1;
  }

  const auto decimate_traj = motion_utils::convertToTrajectory(trajectory);
  // 这个函数 extendTrajectory
  // 的目的是将一个给定的轨迹（input）在末尾延长指定的距离（extend_distance），
  // 并以指定的步长（step_length）生成新的轨迹点
  const auto extended_traj = extendTrajectory(decimate_traj, 5.0, 1.0);

  // calculate extended trajectory polygons
  const auto extended_traj_polygons =
    polygon_utils::createOneStepPolygons(extended_traj, vehicle_info, 5);

  std::vector<TargetOncomingVehicle> target_obstacles;

  for (const auto & predicted_object : predicted_objects.objects) {
    const auto object_id = toHexString(predicted_object.object_id).substr(0, 4);
    if(predicted_object.classification.empty()) {
        continue;
    }
    // 将障碍物分类为车辆以外的类别时，忽略该障碍物。这里使用了预测对象的分类信息来确定障碍物的类型。代码提前
    if (
      predicted_object.classification.at(0).label != CAR &&
      predicted_object.classification.at(0).label != TRUCK &&
      predicted_object.classification.at(0).label != BUS) {
        if (is_showing_debug_info_) {
            InfoLog("Ignore obstacle (%s) since it is not vehicle.", object_id.c_str());
        }
      // std::cout << "it is not vehicle :"<<object_id.c_str()<<"\n";
      continue;
    }

    const auto current_object_pose = velocity_limiter_utils::getCurrentObjectPose(
      predicted_object, predicted_objects.header, current_time, true);

    // const auto & object_velocity =
    //   predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x;

    // rough detection area filtering without polygons
    const double dist_from_obstacle_to_traj =
      motion_utils::calcLateralOffset(extended_traj.points, current_object_pose.pose.position);
    obstacle_max_length = calcObjectMaxLength(predicted_object.shape);
    obstacle_min_length = calcObjectMinLength(predicted_object.shape);

    // todo vector 历史障碍物信息及车辆减速的速度
    const double object_vel =
      predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x;

    if (
      std::fabs(dist_from_obstacle_to_traj) >
      vehicle_info.vehicle_width_m + obstacle_max_length + check_width) {
      // std::cout << "it is far from the trajectory:"<<object_id.c_str()<<"\n";
        if (is_showing_debug_info_) {
            InfoLog("Ignore obstacle (%s) since it is far from the trajectory.", object_id.c_str());
        }
      // std::cout << "it is far from the trajectory:"<<object_id.c_str()<<"\n";
      // std::cout << "00000000000000000000000dist_from_obstacle_to_traj is:"<< dist_from_obstacle_to_traj <<"\n";
      // std::cout << "000000000000000000000000obstacle_min_length is:"<< obstacle_min_length <<"\n";
      continue;
    }
    if (std::fabs(dist_from_obstacle_to_traj) < vehicle_info.vehicle_width_m) {
        if (is_showing_debug_info_) {
            InfoLog("Ignore obstacle (%s) since it is close to the trajectory,and it is considered in other node.",
        object_id.c_str());
        }
      // std::cout << "it is too close to the trajectory:"<<object_id.c_str()<<"\n";
      // std::cout << "000000000000000000000000dist_from_obstacle_to_traj is:"<<dist_from_obstacle_to_traj <<"\n";
      // std::cout << "000000000000000000000000obstacle_min_length is:"<<obstacle_min_length <<"\n";
      continue;
    }

    if (std::fabs(object_vel) < 1.0) {
        if (is_showing_debug_info_) {
            InfoLog("Ignore outside obstacle (%s) since the obstacle velocity is low.", object_id.c_str());
        }
      // std::cout << "the obstacle velocity is low :"<<object_id.c_str()<<"\n";
      continue;
    }

    if (dist_from_obstacle_to_traj < 0) {
        if (is_showing_debug_info_) {
            InfoLog("Ignore obstacle (%s) since it is not not a vehicle in the opposite lane.", object_id.c_str());
        }
      // std::cout << "is not not a vehicle in the opposite lane:"<<object_id.c_str()<<"\n";
      // std::cout << "0000000000000000000000dist_from_obstacle_to_traj is:"<<dist_from_obstacle_to_traj <<"\n";
      // std::cout << "00000000000000000000000obstacle_min_length is:"<< obstacle_min_length <<"\n";
      continue;
    }

    // calculate current collision points
    std::vector<AC_ROS::geometry_msgs::msg::PointStamped> closest_collision_points;
    // 检测一个轨迹（traj）与一个障碍物（由 obj_pose 和 shape 定义）之间是否存在碰撞，并返回发生碰撞的轨迹段索引
    const auto first_within_idx = polygon_utils::getCollisionIndex(
        extended_traj, extended_traj_polygons, current_object_pose, predicted_object.shape,
        closest_collision_points,20);//2.5

    // todo 纵向距离 判断 大于100米 暂时不考虑减速
    // template <class T>
    // boost::optional<double> calcSignedArcLength(
    //     const T & points, const geometry_msgs::msg::Pose & src_pose,
    //     const geometry_msgs::msg::Point & dst_point,
    //     const double max_dist = std::numeric_limits<double>::max(),
    //     const double max_yaw = std::numeric_limits<double>::max())
    // calcSignedArcLength
    // return calcSignedArcLength(
    //     output, ego_pose.position, ego_seg_idx, getPoint(stop_point.point), stop_seg_idx);

    // if (first_within_idx) {
    //     std::cout << "First collision index: " << *first_within_idx << std::endl;
    // } else {
    //     std::cout << "First collision index: No collision detected." << std::endl;
    // }

    std::vector<AC_ROS::geometry_msgs::msg::PointStamped> collision_points;
    std::vector<size_t> collision_index;
    if(first_within_idx){
    //   std::cout << "2222222222222222dist_from_obstacle_to_traj is:"<< dist_from_obstacle_to_traj <<"\n";
      collision_points = polygon_utils::getPoseCollisionPoints(
          extended_traj, extended_traj_polygons, current_object_pose,
          predicted_object.shape, vehicle_info.max_longitudinal_offset_m,
          is_driving_forward, collision_index,20);//2.5
        const auto target_obstacle = TargetOncomingVehicle(
            current_time, predicted_object, object_vel, collision_points,dist_from_obstacle_to_traj);
        target_obstacles.push_back(target_obstacle);
        lateral_distance = dist_from_obstacle_to_traj - vehicle_info.vehicle_width_m - obstacle_min_length;
        // std::cout << "222222222222222222vehicle_info.vehicle_width_m is:"<< vehicle_info.vehicle_width_m <<"\n";
        // std::cout << "222222222222222222obstacle_min_length is:"<< obstacle_min_length <<"\n";
        // std::cout << "222222222222222222lateral_distance is:"<< lateral_distance <<"\n";
        if(min_dist_from_obstacle_to_traj>lateral_distance){
            min_dist_from_obstacle_to_traj=lateral_distance;
            // std::cout << "222222222222222222min_dist_from_obstacle_to_traj is:"<< min_dist_from_obstacle_to_traj <<"\n";
        }
   }
    else{
        if (is_showing_debug_info_) {
            InfoLog("Ignore obstacle (%s) since it has no collision index.", object_id.c_str());
        }
        continue;
    }
  }

  if (target_obstacles.empty()) {
    // Ignore vehicle obstacles outside the trajectory, whose predicted path
    // overlaps the ego trajectory in a certain time.
    if (is_showing_debug_info_) {
      InfoLog("Ignore outside obstacle.");
    }
    return 1;
  }
  else{
    //     if (min_dist_from_obstacle_to_traj < ignore_distance_min && pre_ego_velocity_rate==1) {
    //         ego_velocity_rate = 0.5;
    //     }else if (min_dist_from_obstacle_to_traj < distance_2 && min_dist_from_obstacle_to_traj >= ignore_distance_min && pre_ego_velocity_rate==1) {
    //         ego_velocity_rate = 0.8;
    //     }else if (min_dist_from_obstacle_to_traj >= distance_1 && min_dist_from_obstacle_to_traj < ignore_distance_max && pre_ego_velocity_rate==0.5) {
    //         ego_velocity_rate = 0.8;
    //     }else if (min_dist_from_obstacle_to_traj >= ignore_distance_max && pre_ego_velocity_rate==0.8) {
    //         ego_velocity_rate = 1;
    //     }

    if (pre_ego_velocity_rate==1){
        if(min_dist_from_obstacle_to_traj < params_.ignore_distance_min){///<1
            ego_velocity_rate = 0.5;
        }

        if(min_dist_from_obstacle_to_traj>= params_.ignore_distance_min){///>1
            ego_velocity_rate = 1;
        }
    }

    if (pre_ego_velocity_rate==0.5){
        if(min_dist_from_obstacle_to_traj < params_.distance_1){//<1.5
            ego_velocity_rate = 0.5;
        }
        if(min_dist_from_obstacle_to_traj >= params_.distance_1 && min_dist_from_obstacle_to_traj < params_.ignore_distance_max){///<1.5-2.5
            ego_velocity_rate = 0.8;
        }
        if(min_dist_from_obstacle_to_traj>= params_.ignore_distance_max){///>2.5
            ego_velocity_rate = 1;
        }
    }
    if (pre_ego_velocity_rate==0.8){
        if(min_dist_from_obstacle_to_traj < params_.distance_1){///<1
            ego_velocity_rate = 0.5;
        }
        if(min_dist_from_obstacle_to_traj >= params_.distance_1 && min_dist_from_obstacle_to_traj < params_.ignore_distance_max){///<1-2
            ego_velocity_rate = 0.8;
        }
        if(min_dist_from_obstacle_to_traj>= params_.ignore_distance_max){///>2.5
            ego_velocity_rate = 1;
        }
    }
  }

    // std::cout << "3333333333333333333ego_velocity_rate is:"<< ego_velocity_rate <<"\n";
    // std::cout << "3333333333333333333pre_ego_velocity_rate is:"<< pre_ego_velocity_rate <<"\n";

    pre_ego_velocity_rate = ego_velocity_rate;
    // std::cout << "4444444444444444444ego_velocity_rate is:"<< ego_velocity_rate <<"\n";
    return ego_velocity_rate;
}


double Obstacle_velocity_limiter::calcObjectMaxLength(const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape)
{
    if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::BOUNDING_BOX) {
        std::cout << "@@@ max shape.type is:BOUNDING_BOX" << std::endl;
    } else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::CYLINDER) {
        std::cout << "@@@ max shape.type is:CYLINDER" << std::endl;
    } else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::POLYGON) {
        std::cout << "@@@ max shape.type is:POLYGON" << std::endl;
    }

    if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::BOUNDING_BOX) {
        return std::hypot(shape.dimensions.x / 2.0, shape.dimensions.y / 2.0);
    }
    else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::CYLINDER) {
        return shape.dimensions.x / 2.0;
    }
    else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::POLYGON) {
        double max_length_to_point = 0.0;
        for (const auto & rel_point : shape.footprint.points) {
            const double length_to_point = std::hypot(rel_point.x, rel_point.y);
            if (max_length_to_point < length_to_point) {
                max_length_to_point = length_to_point;
            }
        }
        return max_length_to_point;
    }

    throw std::logic_error("The shape type is not supported in obstacle_velocity_limiter.");
}
double Obstacle_velocity_limiter::calcObjectMinLength(const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape)
{
    std::cout << "@@@ shape.type is:" << shape.type << "\n";

    if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::BOUNDING_BOX) {
        std::cout << "@@@ max shape.type is:BOUNDING_BOX" << std::endl;
    } else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::CYLINDER) {
        std::cout << "@@@ max shape.type is:CYLINDER" << std::endl;
    } else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::POLYGON) {
        std::cout << "@@@ max shape.type is:POLYGON" << std::endl;
    }

    if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::BOUNDING_BOX) {
        if (shape.dimensions.x <= shape.dimensions.y){
            return shape.dimensions.x / 2.0;
        }else{
            return shape.dimensions.y / 2.0;
        }
    } else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::CYLINDER) {
        return shape.dimensions.x / 2.0;
    } else if (shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::POLYGON) {
        double min_length_to_point = 0.0;
        for (const auto rel_point : shape.footprint.points) {
            const double length_to_point = std::hypot(rel_point.x, rel_point.y);
            if (min_length_to_point < length_to_point) {
                min_length_to_point = length_to_point;
            }
        }
        return min_length_to_point;
    }

    throw std::logic_error("The shape type is not supported in obstacle_velocity_limiter.");
}


// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initSubTrajectory()
{
    return Obstacle_velocity_limiterBase::initSubTrajectory();
}

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onPubTrajectoryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onPubTrajectoryState(ctx, state);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initPubTrajectory()
{
    auto ret = Obstacle_velocity_limiterBase::initPubTrajectory();
    return ret;
}
// Communication: Trajectory data subscription and publication ***

// *** Communication: OccupancyGrid data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onSubOccupancyGridState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onSubOccupancyGridState(ctx, state);
}

// It will be called when the message of the service is received
void Obstacle_velocity_limiter::onSubOccupancyGridEvent(
    const core::ContextInfo&,
    const ACRT::nav_msgs::msg::OccupancyGrid* event)
{
    OccupancyGrid grid_input;
    grid_input.header = event->header;
    grid_input.info   = event->info;
    grid_input.data   = event->data;

    occupancy_grid_ptr_ = std::make_shared<OccupancyGrid>(grid_input);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initSubOccupancyGrid()
{
    return Obstacle_velocity_limiterBase::initSubOccupancyGrid();
}
// Communication: OccupancyGrid data subscription and publication ***

// *** Communication: PointCloud data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onSubPointcloudState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onSubPointcloudState(ctx, state);
}

// It will be called when the message of the service is received
void Obstacle_velocity_limiter::onSubPointcloudEvent(const core::ContextInfo&,
    const ACRT::sensor_msgs::msg::PointCloud2* event)
{
    PointCloud pointcloud_input;
    pointcloud_input.header       = event->header;
    pointcloud_input.height       = event->height;
    pointcloud_input.width        = event->width;
    pointcloud_input.fields       = event->fields;
    pointcloud_input.is_bigendian = event->is_bigendian;
    pointcloud_input.point_step   = event->point_step;
    pointcloud_input.row_step     = event->row_step;
    pointcloud_input.is_dense     = event->is_dense;
    pointcloud_input.data         = std::move(event->data);

    pointcloud_ptr_ = std::make_shared<PointCloud>(pointcloud_input);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initSubPointcloud()
{
    return Obstacle_velocity_limiterBase::initSubPointcloud();
}

// Communication: PointCloud data subscription and publication ***

// *** Communication: PredictedObjects data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onSubObjectsState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onSubObjectsState(ctx, state);
}

// It will be called when the message of the service is received
void Obstacle_velocity_limiter::onSubObjectsEvent(const core::ContextInfo&,
    const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    PredictedObjects objects_input;
    objects_input.header   = event->header;
    objects_input.objects  = std::move(event->objects);
    dynamic_obstacles_ptr_ = std::make_shared<PredictedObjects>(objects_input);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initSubObjects()
{
    return Obstacle_velocity_limiterBase::initSubObjects();
}

// Communication: PredictedObjects data subscription and publication ***

// *** Communication: Odometry data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onSubOdomState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onSubOdomState(ctx, state);
}

// It will be called when the message of the service is received
void Obstacle_velocity_limiter::onSubOdomEvent(const core::ContextInfo&,
    const ACRT::nav_msgs::msg::Odometry* event)
{
    current_ego_velocity_ = static_cast<Float>(event->twist.twist.linear.x);
    AC_ROS::geometry_msgs::msg::PoseStamped current_pose;
    current_pose.header = event->header;
    current_pose.pose   = event->pose.pose;

    current_pose_ptr_
        = std::make_shared<const AC_ROS::geometry_msgs::msg::PoseStamped>(
            current_pose);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initSubOdom()
{
    return Obstacle_velocity_limiterBase::initSubOdom();
}

// Communication: Odometry data subscription and publication ***

// *** Communication: HADMapBin data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onMapSubState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onMapSubState(ctx, state);
}

// It will be called when the message of the service is received
void Obstacle_velocity_limiter::onMapSubEvent(const core::ContextInfo&,
    const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin msg
        = migration_utils::convert2RosMsg(*event);

    lanelet::utils::conversion::fromBinMsg(msg, lanelet_map_ptr_);
    static_map_obstacles_ = extractStaticObstacles(
        *lanelet_map_ptr_, obstacle_params_.static_map_tags);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initMapSub()
{
    return Obstacle_velocity_limiterBase::initMapSub();
}

// Communication: HADMapBin data subscription and publication ***

// *** Communication: Int64 data subscription and publication

void Obstacle_velocity_limiter::onPubRuntimeState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onPubRuntimeState(ctx, state);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initPubRuntime()
{
    auto ret = Obstacle_velocity_limiterBase::initPubRuntime();
    return ret;
}
// Communication: Int64 data subscription and publication ***

// *** Communication: MarkerArray data subscription and publication

// It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onPubDebugMarkersState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onPubDebugMarkersState(ctx, state);
}

// It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initPubDebugMarkers()
{
    auto ret = Obstacle_velocity_limiterBase::initPubDebugMarkers();
    return ret;
}

// Communication: InfrastructureCommandArray data subscription and publication ***


// *** Communication: InfrastructureCommandArray data subscription and publication

//It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onSubCommandState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onSubCommandState(ctx, state);
}

//It will be called when the message of the service is received
void Obstacle_velocity_limiter::onSubCommandEvent(const core::ContextInfo&, const ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray* event)
{
    isCommandArray(event);
}

//It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initSubCommand()
{
    return Obstacle_velocity_limiterBase::initSubCommand();
}
// Communication: InfrastructureCommandArray data subscription and publication ***



// *** Communication: VelocityLimit data subscription and publication

//It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onPubVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onPubVelLimitState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initPubVelLimit()
{
    auto ret = Obstacle_velocity_limiterBase::initPubVelLimit();
    return ret;
}
// Communication: VelocityLimit data subscription and publication ***


// *** Communication: VelocityLimitClearCommand data subscription and publication
//It will be called when the state of the service is changed
void Obstacle_velocity_limiter::onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_velocity_limiterBase::onPubClearVelLimitState(ctx, state);
}

//It will be called when the body context is initialized
bool Obstacle_velocity_limiter::initPubClearVelLimit()
{
    auto ret = Obstacle_velocity_limiterBase::initPubClearVelLimit();
    return ret;
}
// Communication: VelocityLimitClearCommand data subscription and publication ***


void Obstacle_velocity_limiter::onParameterCallback (const acfw::cs::client::CSValues& changedValues)
{
    for (const auto& value : changedValues) {
        if (0 == value.getKey().compare("distance_buffer")) {
            params_.distance_buffer = value;
            projection_params_.extra_length
                = vehicle_front_offset_ + params_.distance_buffer;
        }
        else if (0 == value.getKey().compare("trajectory_preprocessing_start_distance")) {
            params_.trajectory_preprocessing_start_distance = value;
            preprocessing_params_.start_distance
                = static_cast<Float>(params_.trajectory_preprocessing_start_distance);
        }
        else if (0 == value.getKey().compare("trajectory_preprocessing_downsample_factor")) {
            params_.trajectory_preprocessing_downsample_factor = value;
            preprocessing_params_.downsample_factor
                = static_cast<int>(params_.trajectory_preprocessing_downsample_factor);
        }
        else if (0 == value.getKey().compare("trajectory_preprocessing_calculate_steering_angles")) {
            params_.trajectory_preprocessing_calculate_steering_angles = value;
            preprocessing_params_.calculate_steering_angles
                = static_cast<bool>(params_.trajectory_preprocessing_calculate_steering_angles);
        }
        else if (0 == value.getKey().compare("trajectory_preprocessing_max_length")) {
            params_.trajectory_preprocessing_max_length = value;
            preprocessing_params_.max_length
                = static_cast<Float>(params_.trajectory_preprocessing_max_length);
        }
        else if (0 == value.getKey().compare("trajectory_preprocessing_max_duration")) {
            params_.trajectory_preprocessing_max_duration = value;
            preprocessing_params_.max_duration
                = static_cast<Float>(params_.trajectory_preprocessing_max_duration);
        }
        else if (0 == value.getKey().compare("min_adjusted_velocity")) {
            params_.min_adjusted_velocity = value;
            velocity_params_.min_velocity = static_cast<Float>(params_.min_adjusted_velocity);
        }
        else if (0 == value.getKey().compare("max_deceleration")) {
            params_.max_deceleration = value;
            velocity_params_.max_deceleration
                = static_cast<Float>(params_.max_deceleration);
        }
        else if (0 == value.getKey().compare("min_ttc")) {
            params_.min_ttc = value;
            const auto min_ttc = static_cast<Float>(params_.min_ttc);
            if (min_ttc > 0.0) {
                projection_params_.duration = min_ttc;
            }
            else {
                ErrorLog("duration of forward projection must be positive");
            }
        }
        else if (0 == value.getKey().compare("obstacles_dynamic_source")) {
            params_.obstacles_dynamic_source = static_cast<acfw::cs::client::String>(value);
            if (!obstacle_params_.updateType(params_.obstacles_dynamic_source)) {
                ErrorLog("dynamic_source value must be 'pointcloud' or 'occupancy_grid'");
            }
        }
        else if (0 == value.getKey().compare("obstacles_occupancy_grid_threshold")) {
            params_.obstacles_occupancy_grid_threshold = value;
            obstacle_params_.occupancy_grid_threshold
                = static_cast<int8_t>(params_.obstacles_occupancy_grid_threshold);
        }
        else if (0 == value.getKey().compare("obstacles_dynamic_obstacles_buffer")) {
            params_.obstacles_dynamic_obstacles_buffer = value;
            obstacle_params_.dynamic_obstacles_buffer
                = static_cast<Float>(params_.obstacles_dynamic_obstacles_buffer);
        }
        else if (0 == value.getKey().compare("obstacles_dynamic_obstacles_min_vel")) {
            params_.obstacles_dynamic_obstacles_min_vel = value;
            obstacle_params_.dynamic_obstacles_min_vel
                = static_cast<Float>(params_.obstacles_dynamic_obstacles_min_vel);
        }
        else if (0 == value.getKey().compare("obstacles_static_map_tags")) {
            params_.obstacles_static_map_tags = value;
            obstacle_params_.static_map_tags
                = std::vector<std::string>(params_.obstacles_static_map_tags.begin(), params_.obstacles_static_map_tags.end());
            if (lanelet_map_ptr_) {
                static_map_obstacles_ = extractStaticObstacles(
                    *lanelet_map_ptr_, obstacle_params_.static_map_tags);
            }
        }
        else if (0 == value.getKey().compare("obstacles_filter_envelope")) {
            params_.obstacles_filter_envelope = value;
            obstacle_params_.filter_envelope = static_cast<bool>(params_.obstacles_filter_envelope);
        }
        else if (0 == value.getKey().compare("obstacles_ignore_obstacles_on_path")) {
            params_.obstacles_ignore_obstacles_on_path = value;
            obstacle_params_.ignore_on_path = static_cast<bool>(params_.obstacles_ignore_obstacles_on_path);
        }
        else if (0 == value.getKey().compare("obstacles_ignore_extra_distance")) {
            params_.obstacles_ignore_extra_distance = value;
            obstacle_params_.ignore_extra_distance
                = static_cast<Float>(params_.obstacles_ignore_extra_distance);
        }
        else if (0 == value.getKey().compare("obstacles_rtree_min_points")) {
            params_.obstacles_rtree_min_points = value;
            obstacle_params_.updateRtreeMinPoints(
                static_cast<int>(params_.obstacles_rtree_min_points));
        }
        else if (0 == value.getKey().compare("obstacles_rtree_min_segments")) {
            params_.obstacles_rtree_min_segments = value;
            obstacle_params_.updateRtreeMinSegments(
                static_cast<int>(params_.obstacles_rtree_min_segments));
        }
        else if (0 == value.getKey().compare("simulation_model")) {
            params_.simulation_model = static_cast<acfw::cs::client::String>(value);
            if (!projection_params_.updateModel(params_.simulation_model)) {
                ErrorLog("Unknown forward projection model");
            }
        }
        else if (0 == value.getKey().compare("simulation_nb_points")) {
            params_.simulation_nb_points = value;
            if (!projection_params_.updateNbPoints(
                    static_cast<int>(params_.simulation_nb_points))) {
                ErrorLog("number of points for projections must be at least 2");
            }
        }
        else if (0 == value.getKey().compare("simulation_steering_offset")) {
            params_.simulation_steering_offset = value;
            projection_params_.steering_angle_offset = params_.simulation_steering_offset;
        }
        else if (0 == value.getKey().compare("simulation_distance_method")) {
            params_.simulation_distance_method = static_cast<acfw::cs::client::String>(value);
            projection_params_.updateDistanceMethod(params_.simulation_distance_method);
        }
        else {
            WarnLog("cannot find cs key : %s", value.getKey().c_str());
        }
    }
};

bool Obstacle_velocity_limiter::validInputs(
    const boost::optional<size_t>& ego_idx)
{
    int64_t one_sec = 1000;
    if (!occupancy_grid_ptr_)
        WarnLogThrottle(one_sec, "Occupancy grid not yet received");
    if (!dynamic_obstacles_ptr_)
        WarnLogThrottle(one_sec, "Dynamic obstacles not yet received");
    if (!ego_idx)
        WarnLogThrottle(
            one_sec, "Cannot calculate ego index on the trajectory");
    if (!current_ego_velocity_)
        WarnLogThrottle(one_sec, "Current ego velocity not yet received");

    return occupancy_grid_ptr_ && dynamic_obstacles_ptr_ && ego_idx
        && current_ego_velocity_;
}

// Export the runnable(Obstacle_velocity_limiter) definition for external
// loader
EXPORT_RUNNABLE_DEFINITION(Obstacle_velocity_limiter)

}  // namespace planning
}  // namespace wch_design