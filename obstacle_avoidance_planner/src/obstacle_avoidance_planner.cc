#include "obstacle_avoidance_planner.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include <iostream>

#include "interpolation/spline_interpolation_points_2d.h"
#include "motion_utils/motion_utils.h"
#include "obstacle_avoidance_planner/utils/cv_utils.h"
#include "obstacle_avoidance_planner/utils/debug_utils.h"
#include "obstacle_avoidance_planner/utils/utils.h"

#include <transform_frame_ac/tf2/utils.h>
#include "tier4_autoware_utils/ros/update_param.h"
#include "vehicle_info_util/vehicle_info_util.h"

#include "geometry_msgs.h"
#include "std_msgs.h"
#include "visualization_msgs.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>
// from autoware

using namespace transform_frame_ac;

namespace wch_design
{
namespace planning
{

namespace
{
std::tuple<std::vector<double>, std::vector<double>> calcVehicleCirclesInfo(
  const VehicleParam & vehicle_param, const size_t circle_num, const double rear_radius_ratio,
  const double front_radius_ratio)
{
  std::vector<double> longitudinal_offsets;
  std::vector<double> radiuses;

  {  // 1st circle (rear)
    longitudinal_offsets.push_back(-vehicle_param.rear_overhang);
    radiuses.push_back(vehicle_param.width / 2.0 * rear_radius_ratio);
  }

  {  // 2nd circle (front)
    const double radius = std::hypot(
      vehicle_param.length / static_cast<double>(circle_num) / 2.0, vehicle_param.width / 2.0);

    const double unit_lon_length = vehicle_param.length / static_cast<double>(circle_num);
    const double longitudinal_offset =
      unit_lon_length / 2.0 + unit_lon_length * (circle_num - 1) - vehicle_param.rear_overhang;

    longitudinal_offsets.push_back(longitudinal_offset);
    radiuses.push_back(radius * front_radius_ratio);
  }

  return {radiuses, longitudinal_offsets};
}

std::tuple<std::vector<double>, std::vector<double>> calcVehicleCirclesInfo(
  const VehicleParam & vehicle_param, const size_t circle_num, const double radius_ratio)
{
  std::vector<double> longitudinal_offsets;
  std::vector<double> radiuses;

  const double radius =
    std::hypot(
      vehicle_param.length / static_cast<double>(circle_num) / 2.0, vehicle_param.width / 2.0) *
    radius_ratio;
  const double unit_lon_length = vehicle_param.length / static_cast<double>(circle_num);

  for (size_t i = 0; i < circle_num; ++i) {
    longitudinal_offsets.push_back(
      unit_lon_length / 2.0 + unit_lon_length * i - vehicle_param.rear_overhang);
    radiuses.push_back(radius);
  }

  return {radiuses, longitudinal_offsets};
}

std::tuple<std::vector<double>, std::vector<double>> calcVehicleCirclesInfoByBicycleModel(
  const VehicleParam & vehicle_param, const size_t circle_num, const double rear_radius_ratio,
  const double front_radius_ratio)
{
  std::vector<double> longitudinal_offsets;
  std::vector<double> radiuses;

  {  // 1st circle (rear wheel)
    longitudinal_offsets.push_back(0.0);
    radiuses.push_back(vehicle_param.width / 2.0 * rear_radius_ratio);
  }

  {  // 2nd circle (front wheel)
    const double radius = std::hypot(
      vehicle_param.length / static_cast<double>(circle_num) / 2.0, vehicle_param.width / 2.0);

    const double unit_lon_length = vehicle_param.length / static_cast<double>(circle_num);
    const double longitudinal_offset =
      unit_lon_length / 2.0 + unit_lon_length * (circle_num - 1) - vehicle_param.rear_overhang;

    longitudinal_offsets.push_back(longitudinal_offset);
    radiuses.push_back(radius * front_radius_ratio);
  }

  return {radiuses, longitudinal_offsets};
}

[[maybe_unused]] void fillYawInTrajectoryPoint(std::vector<TrajectoryPoint> & traj_points)
{
  std::vector<AC_ROS::geometry_msgs::msg::Point> points;
  for (const auto & traj_point : traj_points) {
    points.push_back(traj_point.pose.position);
  }
  const auto yaw_vec = interpolation::splineYawFromPoints(points);

  for (size_t i = 0; i < traj_points.size(); ++i) {
    traj_points.at(i).pose.orientation =
      tier4_autoware_utils::createQuaternionFromYaw(yaw_vec.at(i));
  }
}

template <class T>
[[maybe_unused]] size_t findNearestIndexWithSoftYawConstraints(
  const std::vector<T> & points, const AC_ROS::geometry_msgs::msg::Pose & pose, const double dist_threshold,
  const double yaw_threshold)
{
  const auto nearest_idx_optional =
    motion_utils::findNearestIndex(points, pose, dist_threshold, yaw_threshold);
  return nearest_idx_optional ? *nearest_idx_optional
                              : motion_utils::findNearestIndex(points, pose.position);
}

template <>
[[maybe_unused]] size_t findNearestIndexWithSoftYawConstraints(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & points, const AC_ROS::geometry_msgs::msg::Pose & pose,
  const double dist_threshold, const double yaw_threshold)
{
  const auto points_with_yaw = points_utils::convertToPosesWithYawEstimation(points);

  return findNearestIndexWithSoftYawConstraints(
    points_with_yaw, pose, dist_threshold, yaw_threshold);
}

template <class T>
[[maybe_unused]] size_t findNearestSegmentIndexWithSoftYawConstraints(
  const std::vector<T> & points, const AC_ROS::geometry_msgs::msg::Pose & pose, const double dist_threshold,
  const double yaw_threshold)
{
  const auto nearest_idx_optional =
    motion_utils::findNearestSegmentIndex(points, pose, dist_threshold, yaw_threshold);
  return nearest_idx_optional ? *nearest_idx_optional
                              : motion_utils::findNearestSegmentIndex(points, pose.position);
}

template <>
[[maybe_unused]] size_t findNearestSegmentIndexWithSoftYawConstraints(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & points, const AC_ROS::geometry_msgs::msg::Pose & pose,
  const double dist_threshold, const double yaw_threshold)
{
  const auto points_with_yaw = points_utils::convertToPosesWithYawEstimation(points);

  return findNearestSegmentIndexWithSoftYawConstraints(
    points_with_yaw, pose, dist_threshold, yaw_threshold);
}

template <typename T1, typename T2>
size_t searchExtendedZeroVelocityIndex(
  const std::vector<T1> & fine_points, const std::vector<T2> & vel_points,
  const double yaw_threshold)
{
  const auto opt_zero_vel_idx = motion_utils::searchZeroVelocityIndex(vel_points);
  const size_t zero_vel_idx = opt_zero_vel_idx ? opt_zero_vel_idx.get() : vel_points.size() - 1;
  return findNearestIndexWithSoftYawConstraints(
    fine_points, vel_points.at(zero_vel_idx).pose, std::numeric_limits<double>::max(),
    yaw_threshold);
}

Trajectory createTrajectory(
  const std::vector<TrajectoryPoint> & traj_points, const AC_ROS::std_msgs::msg::Header & header)
{
  auto traj = motion_utils::convertToTrajectory(traj_points);
  traj.header = header;

  return traj;
}

std::vector<TrajectoryPoint> resampleTrajectoryPoints(
  const std::vector<TrajectoryPoint> & traj_points, const double interval)
{
  const auto traj = motion_utils::convertToTrajectory(traj_points);
  const auto resampled_traj = motion_utils::resampleTrajectory(traj, interval);

  // convert Trajectory to std::vector<TrajectoryPoint>
  std::vector<TrajectoryPoint> resampled_traj_points;
  for (const auto & point : resampled_traj.points) {
    resampled_traj_points.push_back(point);
  }

  return resampled_traj_points;
}
}  // namespace

//Initialize the runnable instance when it starts
bool Obstacle_avoidance_planner::init() noexcept
{
    auto ret = Obstacle_avoidance_plannerBase::init();
    if (!ret)
    {
        ErrorLog("Obstacle_avoidance_planner runnable init failure !");
        return false;
    }

    // TODO: add other init code here by need
    eb_solved_count_ = 0;
    
    // cs api to declare parameters
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Obstacle_avoidance_planner constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Obstacle_avoidance_planner constructor, cs is already");
    }
    else
    {
        WarnLog("Obstacle_avoidance_planner constructor, cs init fail : %d", (int)result);
    }

    // test example
    // double type
    // max_path_shape_change_dist_for_replan_ = replan_max_path_shape_change_dist();

    // vector<double> type
    // std::vector<double> bounds_search_widths = advanced_mpt_bounds_search_widths();
    
    {  // vehicle param
        vehicle_param_ = VehicleParam{};
        vehicle_param_.width = 1.896;
        vehicle_param_.length = 4.89;
        vehicle_param_.wheelbase = 2.79;
        vehicle_param_.rear_overhang = 1.1;
        vehicle_param_.front_overhang = 1.0;
        vehicle_param_.right_overhang = 0.128;
        vehicle_param_.left_overhang = 0.128;
        vehicle_param_.wheel_tread = 1.64;
    }

    {  // option parameter
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_debug_visualization_marker"});
        is_publishing_debug_visualization_marker_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_clearance_map"});
        is_publishing_clearance_map_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_object_clearance_map"});
        is_publishing_object_clearance_map_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_area_with_objects"});
        is_publishing_area_with_objects_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_showing_debug_info"});
        is_showing_debug_info_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_showing_calculation_time"});
        is_showing_calculation_time_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_stopping_if_outside_drivable_area"});
        is_stopping_if_outside_drivable_area_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_enable_avoidance"});
        enable_avoidance_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_enable_pre_smoothing"});
        enable_pre_smoothing_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_skip_optimization"});
        skip_optimization_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_reset_prev_optimization"});
        reset_prev_optimization_ = csValue;
    }

    {  // trajectory parameter
        traj_param_ = TrajectoryParam{};
        
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_num_sampling_points"});
        traj_param_.num_sampling_points = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_trajectory_length"});
        traj_param_.trajectory_length = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_forward_fixing_min_distance"});
        traj_param_.forward_fixing_min_distance = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_forward_fixing_min_time"});
        traj_param_.forward_fixing_min_time = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_backward_fixing_distance"});
        traj_param_.backward_fixing_distance = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_arc_length_for_trajectory"});
        traj_param_.delta_arc_length_for_trajectory = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_dist_threshold_for_closest_point"});
        traj_param_.delta_dist_threshold_for_closest_point = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_yaw_threshold_for_closest_point"});
        traj_param_.delta_yaw_threshold_for_closest_point = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_yaw_threshold_for_straight"});
        traj_param_.delta_yaw_threshold_for_straight = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_num_fix_points_for_extending"});
        traj_param_.num_fix_points_for_extending = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_dist_for_extending_end_point"});
        traj_param_.max_dist_for_extending_end_point = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_non_fixed_trajectory_length"});
        traj_param_.non_fixed_trajectory_length = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_enable_clipping_fixed_traj"});
        traj_param_.enable_clipping_fixed_traj = csValue;

        // object
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_avoiding_ego_velocity_ms"});
        traj_param_.max_avoiding_ego_velocity_ms = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_avoiding_objects_velocity_ms"});
        traj_param_.max_avoiding_objects_velocity_ms = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_unknown"});
        traj_param_.is_avoiding_unknown = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_car"});
        traj_param_.is_avoiding_car = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_truck"});
        traj_param_.is_avoiding_truck = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_bus"});
        traj_param_.is_avoiding_bus = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_bicycle"});
        traj_param_.is_avoiding_bicycle = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_motorbike"});
        traj_param_.is_avoiding_motorbike = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_pedestrian"});
        traj_param_.is_avoiding_pedestrian = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_animal"});
        traj_param_.is_avoiding_animal = csValue;

        // ego nearest search
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_ego_nearest_dist_threshold"});
        traj_param_.ego_nearest_dist_threshold = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_ego_nearest_yaw_threshold"});
        traj_param_.ego_nearest_yaw_threshold = csValue;
    }

    {  // elastic band parameter
        eb_param_ = EBParam{};

        // common
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_joint_buffer_points"});
        eb_param_.num_joint_buffer_points = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_offset_for_begin_idx"});
        eb_param_.num_offset_for_begin_idx = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_delta_arc_length_for_eb"});
        eb_param_.delta_arc_length_for_eb = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_sampling_points_for_eb"});
        eb_param_.num_sampling_points_for_eb = csValue;
        
        // clearance
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_straight_line"});
        eb_param_.clearance_for_straight_line = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_joint"});
        eb_param_.clearance_for_joint = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_only_smoothing"});
        eb_param_.clearance_for_only_smoothing = csValue;
        
        // qp
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_max_iteration"});
        eb_param_.qp_param.max_iteration = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_eps_abs"});
        eb_param_.qp_param.eps_abs = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_eps_rel"});
        eb_param_.qp_param.eps_rel = csValue;

        // other
        eb_param_.clearance_for_fixing = 0.0;
    }

    {  // mpt param
        mpt_param_ = MPTParam{};

        // option
        // TODO(murooka) implement plan_from_ego
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_plan_from_ego"});
        mpt_param_.plan_from_ego = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_max_plan_from_ego_length"});
        mpt_param_.max_plan_from_ego_length = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_limit_constraint"});
        mpt_param_.steer_limit_constraint = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_fix_points_around_ego"});
        mpt_param_.fix_points_around_ego = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_enable_warm_start"});
        mpt_param_.enable_warm_start = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_enable_manual_warm_start"});
        mpt_param_.enable_manual_warm_start = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_visualize_sampling_num"});
        mpt_visualize_sampling_num_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_is_fixed_point_single"});
        mpt_param_.is_fixed_point_single = csValue;
        
        // common
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_num_curvature_sampling_points"});
        mpt_param_.num_curvature_sampling_points = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_delta_arc_length_for_mpt_points"});
        mpt_param_.delta_arc_length_for_mpt_points = csValue;

        // kinematics
        // mpt_param_.max_steer_rad = vehicle_info.max_steer_angle_rad;
        mpt_param_.max_steer_rad = 0.3139;//R=17 @why 

        // By default, optimization_center_offset will be vehicle_info.wheel_base * 0.8
        // The 0.8 scale is adopted as it performed the best.
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_optimization_center_offset"});
        mpt_param_.optimization_center_offset = csValue;

        // bounds search
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_bounds_search_widths"});
        mpt_param_.bounds_search_widths = csValue;
        std::cout << "bounds_search_widths = " << mpt_param_.bounds_search_widths[0] << ", " 
                                               << mpt_param_.bounds_search_widths[1] << ", " 
                                               << mpt_param_.bounds_search_widths[2] << ", " 
                                               << mpt_param_.bounds_search_widths[3] << std::endl;

        // collision free constraints
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_l_inf_norm"});
        mpt_param_.l_inf_norm = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_constraint"});
        mpt_param_.soft_constraint = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_hard_constraint"});
        mpt_param_.hard_constraint = csValue;

        // TODO(murooka) implement two-step soft constraint
        mpt_param_.two_step_soft_constraint = false;
        // mpt_param_.two_step_soft_constraint =
        // declare_parameter<bool>("advanced.mpt.collision_free_constraints.option.two_step_soft_constraint");

        {   // vehicle_circles
            // NOTE: Vehicle shape for collision free constraints is considered as a set of circles
            acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_method"});
            vehicle_circle_method_ = static_cast<acfw::cs::client::String>(csValue);
            
            if (strcmp(vehicle_circle_method_.c_str(), "uniform_circle") == 0) {
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_uniform_circle_num"});
                vehicle_circle_num_for_calculation_ = csValue;
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_uniform_circle_radius_ratio"});
                vehicle_circle_radius_ratios_.push_back(csValue);

                std::tie(
                mpt_param_.vehicle_circle_radiuses, mpt_param_.vehicle_circle_longitudinal_offsets) =
                calcVehicleCirclesInfo(
                    vehicle_param_, vehicle_circle_num_for_calculation_,
                    vehicle_circle_radius_ratios_.front());
            } else if (strcmp(vehicle_circle_method_.c_str(), "rear_drive") == 0) {
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_num_for_calculation"});
                vehicle_circle_num_for_calculation_ = csValue;
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_rear_radius_ratio"});
                vehicle_circle_radius_ratios_.push_back(csValue);
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_front_radius_ratio"});
                vehicle_circle_radius_ratios_.push_back(csValue);

                for(auto & radius_ratio : vehicle_circle_radius_ratios_) {
                    std::cout << "radius_ratio = " << radius_ratio << std::endl;
                }

                std::tie(
                    mpt_param_.vehicle_circle_radiuses, mpt_param_.vehicle_circle_longitudinal_offsets) =
                    calcVehicleCirclesInfo(
                        vehicle_param_, vehicle_circle_num_for_calculation_,
                        vehicle_circle_radius_ratios_.front(), vehicle_circle_radius_ratios_.back());
            } else if (strcmp(vehicle_circle_method_.c_str(), "bicycle_model") == 0) {
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_bicycle_model_num_for_calculation"});
                vehicle_circle_num_for_calculation_ = csValue;
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_bicycle_model_rear_radius_ratio"});
                vehicle_circle_radius_ratios_.push_back(csValue);
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_bicycle_model_front_radius_ratio"});
                vehicle_circle_radius_ratios_.push_back(csValue);

                std::tie(
                    mpt_param_.vehicle_circle_radiuses, mpt_param_.vehicle_circle_longitudinal_offsets) =
                    calcVehicleCirclesInfoByBicycleModel(
                        vehicle_param_, vehicle_circle_num_for_calculation_,
                        vehicle_circle_radius_ratios_.front(), vehicle_circle_radius_ratios_.back());
            } else {
                throw std::invalid_argument(
                    "advanced.mpt.collision_free_constraints.vehicle_circles.num parameter is invalid.");
            }
        }

        // clearance
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_hard_clearance_from_road"});
        mpt_param_.hard_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_clearance_from_road"});
        mpt_param_.soft_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_second_clearance_from_road"});
        mpt_param_.soft_second_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_extra_desired_clearance_from_road"});
        mpt_param_.extra_desired_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_clearance_from_object"});
        mpt_param_.clearance_from_object = csValue;

        // weight
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_avoidance_weight"});
        mpt_param_.soft_avoidance_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_second_avoidance_weight"});
        mpt_param_.soft_second_avoidance_weight = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_lat_error_weight"});
        mpt_param_.lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_yaw_error_weight"});
        mpt_param_.yaw_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_yaw_error_rate_weight"});
        mpt_param_.yaw_error_rate_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_input_weight"});
        mpt_param_.steer_input_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_rate_weight"});
        mpt_param_.steer_rate_weight = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_lat_error_weight"});
        mpt_param_.obstacle_avoid_lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_yaw_error_weight"});
        mpt_param_.obstacle_avoid_yaw_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_steer_input_weight"});
        mpt_param_.obstacle_avoid_steer_input_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_near_objects_length"});
        mpt_param_.near_objects_length = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_lat_error_weight"});
        mpt_param_.terminal_lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_yaw_error_weight"});
        mpt_param_.terminal_yaw_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_path_lat_error_weight"});
        mpt_param_.terminal_path_lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_path_yaw_error_weight"});
        mpt_param_.terminal_path_yaw_error_weight = csValue;
    }

    {  // replan
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_path_shape_change_dist"});
        max_path_shape_change_dist_for_replan_ = csValue;
        std::cout << "max_path_shape_change_dist_for_replan_ = " << max_path_shape_change_dist_for_replan_ << std::endl;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_ego_moving_dist"});
        max_ego_moving_dist_for_replan_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_delta_time_sec"});
        max_delta_time_sec_for_replan_ = csValue;
    }
    // TODO(murooka) tune this param when avoiding with obstacle_avoidance_planner
    traj_param_.center_line_width = vehicle_param_.width;

    // TODO implement CS indication call back onParam here
    // It will be called when any user parameter is changed so that we can use the new parameters at anywhere

    resetPlanning();

    return true;
}

void Obstacle_avoidance_planner::onParam() {
    {  // option parameter
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_debug_visualization_marker"});
        is_publishing_debug_visualization_marker_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_clearance_map"});
        is_publishing_clearance_map_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_object_clearance_map"});
        is_publishing_object_clearance_map_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_area_with_objects"});
        is_publishing_area_with_objects_ = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_showing_debug_info"});
        is_showing_debug_info_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_showing_calculation_time"});
        is_showing_calculation_time_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_stopping_if_outside_drivable_area"});
        is_stopping_if_outside_drivable_area_ = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_enable_avoidance"});
        enable_avoidance_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_enable_pre_smoothing"});
        enable_pre_smoothing_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_skip_optimization"});
        skip_optimization_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_reset_prev_optimization"});
        reset_prev_optimization_ = csValue;
    }

    {  // trajectory parameter
        // common
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_num_sampling_points"});
        traj_param_.num_sampling_points = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_trajectory_length"});
        traj_param_.trajectory_length = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_forward_fixing_min_distance"});
        traj_param_.forward_fixing_min_distance = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_forward_fixing_min_time"});
        traj_param_.forward_fixing_min_time = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_backward_fixing_distance"});
        traj_param_.backward_fixing_distance = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_arc_length_for_trajectory"});
        traj_param_.delta_arc_length_for_trajectory = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_dist_threshold_for_closest_point"});
        traj_param_.delta_dist_threshold_for_closest_point = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_yaw_threshold_for_closest_point"});
        traj_param_.delta_yaw_threshold_for_closest_point = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_yaw_threshold_for_straight"});
        traj_param_.delta_yaw_threshold_for_straight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_num_fix_points_for_extending"});
        traj_param_.num_fix_points_for_extending = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_dist_for_extending_end_point"});
        traj_param_.max_dist_for_extending_end_point = csValue;

        // object
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_avoiding_ego_velocity_ms"});
        traj_param_.max_avoiding_ego_velocity_ms = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_avoiding_objects_velocity_ms"});
        traj_param_.max_avoiding_objects_velocity_ms = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_unknown"});
        traj_param_.is_avoiding_unknown = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_car"});
        traj_param_.is_avoiding_car = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_truck"});
        traj_param_.is_avoiding_truck = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_bus"});
        traj_param_.is_avoiding_bus = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_bicycle"});
        traj_param_.is_avoiding_bicycle = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_motorbike"});
        traj_param_.is_avoiding_motorbike = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_pedestrian"});
        traj_param_.is_avoiding_pedestrian = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_animal"});
        traj_param_.is_avoiding_animal = csValue;
    }

    {  // elastic band parameter
       // common
       acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_joint_buffer_points"});
       eb_param_.num_joint_buffer_points = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_offset_for_begin_idx"});
       eb_param_.num_offset_for_begin_idx = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_delta_arc_length_for_eb"});
       eb_param_.delta_arc_length_for_eb = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_sampling_points_for_eb"});
       eb_param_.num_sampling_points_for_eb = csValue;
       
       // clearance
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_straight_line"});
       eb_param_.clearance_for_straight_line = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_joint"});
       eb_param_.clearance_for_joint = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_only_smoothing"});
       eb_param_.clearance_for_only_smoothing = csValue;
       
       // qp
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_max_iteration"});
       eb_param_.qp_param.max_iteration = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_eps_abs"});
       eb_param_.qp_param.eps_abs = csValue;
       
       csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_eps_rel"});
       eb_param_.qp_param.eps_rel = csValue;
    }

    {  // mpt param
        // option
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_plan_from_ego"});
        mpt_param_.plan_from_ego = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_max_plan_from_ego_length"});
        mpt_param_.max_plan_from_ego_length = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_limit_constraint"});
        mpt_param_.steer_limit_constraint = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_fix_points_around_ego"});
        mpt_param_.fix_points_around_ego = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_enable_warm_start"});
        mpt_param_.enable_warm_start = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_enable_manual_warm_start"});
        mpt_param_.enable_manual_warm_start = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_visualize_sampling_num"});
        mpt_visualize_sampling_num_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_is_fixed_point_single"});
        mpt_param_.is_fixed_point_single = csValue;

        // common
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_num_curvature_sampling_points"});
        mpt_param_.num_curvature_sampling_points = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_delta_arc_length_for_mpt_points"});
        mpt_param_.delta_arc_length_for_mpt_points = csValue;
        
        // kinematics
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_optimization_center_offset"});
        mpt_param_.optimization_center_offset = csValue;

        // collision_free_constraints
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_l_inf_norm"});
        mpt_param_.l_inf_norm = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_constraint"});
        mpt_param_.soft_constraint = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_hard_constraint"});
        mpt_param_.hard_constraint = csValue;

        {
            // vehicle_circles
            acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_method"});
            vehicle_circle_method_ = static_cast<acfw::cs::client::String>(csValue);
            
            if (strcmp(vehicle_circle_method_.c_str(), "uniform_circle") == 0) {
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_uniform_circle_num"});
                vehicle_circle_num_for_calculation_ = csValue;
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_uniform_circle_radius_ratio"});
                vehicle_circle_radius_ratios_.front() = csValue;

                std::tie(
                    mpt_param_.vehicle_circle_radiuses, mpt_param_.vehicle_circle_longitudinal_offsets) =
                    calcVehicleCirclesInfo(
                        vehicle_param_, vehicle_circle_num_for_calculation_,
                        vehicle_circle_radius_ratios_.front());
            } else if (strcmp(vehicle_circle_method_.c_str(), "rear_drive") == 0) {
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_num_for_calculation"});
                vehicle_circle_num_for_calculation_ = csValue;
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_rear_radius_ratio"});
                vehicle_circle_radius_ratios_.front() = csValue;
                
                csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_front_radius_ratio"});
                vehicle_circle_radius_ratios_.back() = csValue;

                std::tie(
                    mpt_param_.vehicle_circle_radiuses, mpt_param_.vehicle_circle_longitudinal_offsets) =
                    calcVehicleCirclesInfo(
                        vehicle_param_, vehicle_circle_num_for_calculation_,
                        vehicle_circle_radius_ratios_.front(), vehicle_circle_radius_ratios_.back());
            } else {
                throw std::invalid_argument(
                    "advanced.mpt.collision_free_constraints.vehicle_circles.num parameter is invalid.");
            }
        }

        // clearance
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_hard_clearance_from_road"});
        mpt_param_.hard_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_clearance_from_road"});
        mpt_param_.soft_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_second_clearance_from_road"});
        mpt_param_.soft_second_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_extra_desired_clearance_from_road"});
        mpt_param_.extra_desired_clearance_from_road = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_clearance_from_object"});
        mpt_param_.clearance_from_object = csValue;

        // weight
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_avoidance_weight"});
        mpt_param_.soft_avoidance_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_second_avoidance_weight"});
        mpt_param_.soft_second_avoidance_weight = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_lat_error_weight"});
        mpt_param_.lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_yaw_error_weight"});
        mpt_param_.yaw_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_yaw_error_rate_weight"});
        mpt_param_.yaw_error_rate_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_input_weight"});
        mpt_param_.steer_input_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_rate_weight"});
        mpt_param_.steer_rate_weight = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_lat_error_weight"});
        mpt_param_.obstacle_avoid_lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_yaw_error_weight"});
        mpt_param_.obstacle_avoid_yaw_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_steer_input_weight"});
        mpt_param_.obstacle_avoid_steer_input_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_near_objects_length"});
        mpt_param_.near_objects_length = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_lat_error_weight"});
        mpt_param_.terminal_lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_yaw_error_weight"});
        mpt_param_.terminal_yaw_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_path_lat_error_weight"});
        mpt_param_.terminal_path_lat_error_weight = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_path_yaw_error_weight"});
        mpt_param_.terminal_path_yaw_error_weight = csValue;
    }

    {   // replan
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_path_shape_change_dist"});
        max_path_shape_change_dist_for_replan_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_ego_moving_dist"});
        max_ego_moving_dist_for_replan_ = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_delta_time_sec"});
        max_delta_time_sec_for_replan_ = csValue;
    }

    resetPlanning();

}

bool Obstacle_avoidance_planner::IsParamChanged() {
    // Check if any parameter changed
    bool condition_A = false;
    bool condition_B = false;
    bool condition_C = false;

    acfw::cs::client::CSValue csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_debug_visualization_marker"});
    if (is_publishing_debug_visualization_marker_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_clearance_map"});
    if (is_publishing_clearance_map_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_object_clearance_map"});
    if (is_publishing_object_clearance_map_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_publishing_area_with_objects"});
    if (is_publishing_area_with_objects_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_showing_debug_info"});
    if (is_showing_debug_info_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_showing_calculation_time"});
    if (is_showing_calculation_time_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_is_stopping_if_outside_drivable_area"});
    if (is_stopping_if_outside_drivable_area_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_enable_avoidance"});
    if (enable_avoidance_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_enable_pre_smoothing"});
    if (enable_pre_smoothing_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_skip_optimization"});
    if (skip_optimization_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "option_reset_prev_optimization"});
    if (reset_prev_optimization_ != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_num_sampling_points"});
    if (traj_param_.num_sampling_points != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_trajectory_length"});
    if (traj_param_.trajectory_length != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_forward_fixing_min_distance"});
    if (traj_param_.forward_fixing_min_distance != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_forward_fixing_min_time"});
    if (traj_param_.forward_fixing_min_time != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_backward_fixing_distance"});
    if (traj_param_.backward_fixing_distance != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_arc_length_for_trajectory"});
    if (traj_param_.delta_arc_length_for_trajectory != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_dist_threshold_for_closest_point"});
    if (traj_param_.delta_dist_threshold_for_closest_point != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_yaw_threshold_for_closest_point"});
    if (traj_param_.delta_yaw_threshold_for_closest_point != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_delta_yaw_threshold_for_straight"});
    if (traj_param_.delta_yaw_threshold_for_straight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_num_fix_points_for_extending"});
    if (traj_param_.num_fix_points_for_extending != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_dist_for_extending_end_point"});
    if (traj_param_.max_dist_for_extending_end_point != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_avoiding_ego_velocity_ms"});
    if (traj_param_.max_avoiding_ego_velocity_ms != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_max_avoiding_objects_velocity_ms"});
    if (traj_param_.max_avoiding_objects_velocity_ms != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_unknown"});
    if (traj_param_.is_avoiding_unknown != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_car"});
    if (traj_param_.is_avoiding_car != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_truck"});
    if (traj_param_.is_avoiding_truck != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_bus"});
    if (traj_param_.is_avoiding_bus != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_bicycle"});
    if (traj_param_.is_avoiding_bicycle != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_motorbike"});
    if (traj_param_.is_avoiding_motorbike != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_pedestrian"});
    if (traj_param_.is_avoiding_pedestrian != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "trajectory_is_avoiding_animal"});
    if (traj_param_.is_avoiding_animal != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_joint_buffer_points"});
    if (eb_param_.num_joint_buffer_points != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_offset_for_begin_idx"});
    if (eb_param_.num_offset_for_begin_idx != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_delta_arc_length_for_eb"});
    if (eb_param_.delta_arc_length_for_eb != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_num_sampling_points_for_eb"});
    if (eb_param_.num_sampling_points_for_eb != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_straight_line"});
    if (eb_param_.clearance_for_straight_line != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_joint"});
    if (eb_param_.clearance_for_joint != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_clearance_for_only_smoothing"});
    if (eb_param_.clearance_for_only_smoothing != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_max_iteration"});
    if (eb_param_.qp_param.max_iteration != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_eps_abs"});
    if (eb_param_.qp_param.eps_abs != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "eb_eps_rel"});
    if (eb_param_.qp_param.eps_rel != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_plan_from_ego"});
    if (mpt_param_.plan_from_ego != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_max_plan_from_ego_length"});
    if (mpt_param_.max_plan_from_ego_length != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_limit_constraint"});
    if (mpt_param_.steer_limit_constraint != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_fix_points_around_ego"});
    if (mpt_param_.fix_points_around_ego != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_enable_warm_start"});
    if (mpt_param_.enable_warm_start != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_enable_manual_warm_start"});
    if (mpt_param_.enable_manual_warm_start != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_visualize_sampling_num"});
    if (mpt_visualize_sampling_num_ != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_is_fixed_point_single"});
    if (mpt_param_.is_fixed_point_single != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_num_curvature_sampling_points"});
    if (mpt_param_.num_curvature_sampling_points != static_cast<int>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_delta_arc_length_for_mpt_points"});
    if (mpt_param_.delta_arc_length_for_mpt_points != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_optimization_center_offset"});
    if (mpt_param_.optimization_center_offset != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_l_inf_norm"});
    if (mpt_param_.l_inf_norm != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_constraint"});
    if (mpt_param_.soft_constraint != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_hard_constraint"});
    if (mpt_param_.hard_constraint != static_cast<bool>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_hard_clearance_from_road"});
    if (mpt_param_.hard_clearance_from_road != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_clearance_from_road"});
    if (mpt_param_.soft_clearance_from_road != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_second_clearance_from_road"});
    if (mpt_param_.soft_second_clearance_from_road != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_extra_desired_clearance_from_road"});
    if (mpt_param_.extra_desired_clearance_from_road != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_clearance_from_object"});
    if (mpt_param_.clearance_from_object != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_avoidance_weight"});
    if (mpt_param_.soft_avoidance_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_soft_second_avoidance_weight"});
    if (mpt_param_.soft_second_avoidance_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_lat_error_weight"});
    if (mpt_param_.lat_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_yaw_error_weight"});
    if (mpt_param_.yaw_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_yaw_error_rate_weight"});
    if (mpt_param_.yaw_error_rate_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_input_weight"});
    if (mpt_param_.steer_input_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_steer_rate_weight"});
    if (mpt_param_.steer_rate_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_lat_error_weight"});
    if (mpt_param_.obstacle_avoid_lat_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_yaw_error_weight"});
    if (mpt_param_.obstacle_avoid_yaw_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_obstacle_avoid_steer_input_weight"});
    if (mpt_param_.obstacle_avoid_steer_input_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_near_objects_length"});
    if (mpt_param_.near_objects_length != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_lat_error_weight"});
    if (mpt_param_.terminal_lat_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_yaw_error_weight"});
    if (mpt_param_.terminal_yaw_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_path_lat_error_weight"});
    if (mpt_param_.terminal_path_lat_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "mpt_terminal_path_yaw_error_weight"});
    if (mpt_param_.terminal_path_yaw_error_weight != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_path_shape_change_dist"});
    if (max_path_shape_change_dist_for_replan_ != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_ego_moving_dist"});
    if (max_ego_moving_dist_for_replan_ != static_cast<double>(csValue))
        return true;
        
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "replan_max_delta_time_sec"});
    if (max_delta_time_sec_for_replan_ != static_cast<double>(csValue))
        return true;

    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_method"});
    std::string current_vehicle_circle_method = static_cast<acfw::cs::client::String>(csValue);
    condition_B = (strcmp(current_vehicle_circle_method.c_str(), vehicle_circle_method_.c_str()) != 0);
    
    if (condition_B) {
        InfoLog("Obstacle_avoidance_planner parameter condition B Triggered");
    }

    if (strcmp(current_vehicle_circle_method.c_str(), "uniform_circle") == 0) {
        // std::cout << "uniform_circle triggered" << std::endl;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_uniform_circle_num"});
        int current_uniform_circle_num = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_uniform_circle_radius_ratio"});
        double current_uniform_circle_radius_ratio = csValue;
        
        if (vehicle_circle_num_for_calculation_ != current_uniform_circle_num ||
            vehicle_circle_radius_ratios_.front() != current_uniform_circle_radius_ratio) {
            InfoLog("Obstacle_avoidance_planner parameter condition C Triggered");
            condition_C = true;
        }
    } else if (strcmp(current_vehicle_circle_method.c_str(), "rear_drive") == 0) {
        // std::cout << "rear_drive triggered" << std::endl;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_num_for_calculation"});
        int current_rear_drive_num = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_rear_radius_ratio"});
        double current_rear_drive_rear_radius_ratio = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "advanced_mpt_collision_free_constraints_vehicle_circles_rear_drive_front_radius_ratio"});
        double current_rear_drive_front_radius_ratio = csValue;
        
        if (vehicle_circle_num_for_calculation_ != current_rear_drive_num ||
            vehicle_circle_radius_ratios_.front() != current_rear_drive_rear_radius_ratio ||
            vehicle_circle_radius_ratios_.back() != current_rear_drive_front_radius_ratio) {
            InfoLog("Obstacle_avoidance_planner parameter condition C Triggered");
            condition_C = true;
        }
    }
    InfoLog("condition_A = %d, condition_B = %d, condition_C = %d", condition_A, condition_B, condition_C);
    return condition_A || condition_B || condition_C;
}

void Obstacle_avoidance_planner::resetPlanning()
{
  WarnLog("[Obstacle_avoidance_planner] Reset planning");

  costmap_generator_ptr_ = std::make_unique<CostmapGenerator>();

  eb_path_optimizer_ptr_ = std::make_unique<EBPathOptimizer>(
    is_showing_debug_info_, traj_param_, eb_param_, vehicle_param_);

  mpt_optimizer_ptr_ =
    std::make_unique<MPTOptimizer>(is_showing_debug_info_, traj_param_, vehicle_param_, mpt_param_);

  prev_path_points_ptr_ = nullptr;
  resetPrevOptimization();
}

void Obstacle_avoidance_planner::resetPrevOptimization()
{
  prev_optimal_trajs_ptr_ = nullptr;
  eb_solved_count_ = 0;
}

Trajectory Obstacle_avoidance_planner::generateTrajectory(const PlannerData & planner_data)
{
  const auto & p = planner_data;

  // TODO(someone): support backward path
  const auto is_driving_forward = motion_utils::isDrivingForward(p.path.points);
  is_driving_forward_ = is_driving_forward ? is_driving_forward.get() : is_driving_forward_;
  if (!is_driving_forward_) {
    DebugLogThrottle(3000, "[ObstacleAvoidancePlanner] Backward path is NOT supported. Just converting path to "
      "trajectory");

    const auto traj_points = points_utils::convertToTrajectoryPoints(p.path.points);
    return createTrajectory(traj_points, p.path.header);
  }

  // generate optimized trajectory
  const auto optimized_traj_points = generateOptimizedTrajectory(planner_data);
  // generate post processed trajectory
  const auto post_processed_traj_points =
    generatePostProcessedTrajectory(p.path.points, optimized_traj_points, planner_data);

  // convert to output msg type
  return createTrajectory(post_processed_traj_points, p.path.header);
}

std::vector<TrajectoryPoint> Obstacle_avoidance_planner::generateOptimizedTrajectory(
  const PlannerData & planner_data)
{
  stop_watch_.tic(__func__);
  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  if (reset_prev_optimization_) {
    resetPrevOptimization();
  }

  const auto & path = planner_data.path;

  // return prev trajectory if replan is not required
  if (!checkReplan(planner_data)) {
    if (prev_optimal_trajs_ptr_) {
      return prev_optimal_trajs_ptr_->model_predictive_trajectory;
    }

    return points_utils::convertToTrajectoryPoints(path.points);
  }
  prev_replanned_time_ptr_ = std::make_unique<Time>(getTimeStampNow());

  // create clearance maps
  const CVMaps cv_maps = costmap_generator_ptr_->getMaps(
    enable_avoidance_, path, planner_data.objects, traj_param_, debug_data_);

  // calculate trajectory with EB and MPT
  auto optimal_trajs = optimizeTrajectory(planner_data, cv_maps);

  // calculate velocity
  // NOTE: Velocity is not considered in optimization.
  calcVelocity(path.points, optimal_trajs.model_predictive_trajectory);

  // insert 0 velocity when trajectory is over drivable area
  if (is_stopping_if_outside_drivable_area_) {
    insertZeroVelocityOutsideDrivableArea(
      planner_data, optimal_trajs.model_predictive_trajectory, cv_maps);
  }

  publishDebugDataInOptimization(planner_data, optimal_trajs.model_predictive_trajectory);

  // make previous trajectories
  prev_optimal_trajs_ptr_ =
    std::make_unique<Trajectories>(makePrevTrajectories(path.points, optimal_trajs, planner_data));

  debug_data_.msg_stream << "  " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
  return optimal_trajs.model_predictive_trajectory;
}

// check if optimization is required or not.
// NOTE: previous trajectories information will be reset as well in some cases.
bool Obstacle_avoidance_planner::checkReplan(const PlannerData & planner_data)
{
  const auto & p = planner_data;

  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  if (
    !prev_ego_pose_ptr_ || !prev_replanned_time_ptr_ || !prev_path_points_ptr_ ||
    !prev_optimal_trajs_ptr_) {
    return true;
  }

  if (prev_optimal_trajs_ptr_->model_predictive_trajectory.empty()) {
    InfoLog("Replan with resetting optimization since previous optimized trajectory is empty.");
    resetPrevOptimization();
    return true;
  }

  if (isPathShapeChanged(p)) {
    InfoLog("Replan with resetting optimization since path shape was changed.");
    resetPrevOptimization();
    return true;
  }

  if (isPathGoalChanged(p)) {
    InfoLog("Replan with resetting optimization since path goal was changed.");
    resetPrevOptimization();
    return true;
  }

  // For when ego pose is lost or new ego pose is designated in simulation
  const double delta_dist =
    tier4_autoware_utils::calcDistance2d(p.ego_pose, prev_ego_pose_ptr_->position);
  if (delta_dist > max_ego_moving_dist_for_replan_) {
    InfoLog("Replan with resetting optimization since current ego pose is far from previous ego pose.");
    resetPrevOptimization();
    return true;
  }

  // For when ego pose moves far from trajectory
  if (!isEgoNearToPrevTrajectory(p.ego_pose)) {
    InfoLog("Replan with resetting optimization since valid nearest trajectory point from ego was not found.");
    resetPrevOptimization();
    return true;
  }

  const double delta_time_sec = getTimeStampNow().sec - prev_replanned_time_ptr_->sec;
  if (delta_time_sec > max_delta_time_sec_for_replan_) {
    return true;
  }
  return false;
}

bool Obstacle_avoidance_planner::isPathShapeChanged(const PlannerData & planner_data)
{
  if (!prev_path_points_ptr_) {
    return false;
  }
  
  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  const auto & p = planner_data;

  const double max_mpt_length =
    traj_param_.num_sampling_points * mpt_param_.delta_arc_length_for_mpt_points;

  // truncate prev points from ego pose to fixed end points
  const auto prev_begin_idx = findEgoNearestIndex(*prev_path_points_ptr_, p.ego_pose);
  const auto truncated_prev_points =
    points_utils::clipForwardPoints(*prev_path_points_ptr_, prev_begin_idx, max_mpt_length);

  // truncate points from ego pose to fixed end points
  const auto begin_idx = findEgoNearestIndex(p.path.points, p.ego_pose);
  const auto truncated_points =
    points_utils::clipForwardPoints(p.path.points, begin_idx, max_mpt_length);

  // guard for lateral offset
  if (truncated_prev_points.size() < 2 || truncated_points.size() < 2) {
    return false;
  }

  // calculate lateral deviations between truncated path_points and prev_path_points
  for (const auto & prev_point : truncated_prev_points) {
    const double dist =
      std::abs(motion_utils::calcLateralOffset(truncated_points, prev_point.pose.position));
    if (dist > max_path_shape_change_dist_for_replan_) {
      return true;
    }
  }

  return false;
}

bool Obstacle_avoidance_planner::isPathGoalChanged(const PlannerData & planner_data)
{
  const auto & p = planner_data;

  if (!prev_path_points_ptr_) {
    return false;
  }

  constexpr double min_vel = 1e-3;
  if (std::abs(p.ego_vel) > min_vel) {
    return false;
  }

  // NOTE: Path may be cropped and does not contain the goal.
  // Therefore we set a large value to distance threshold.
  constexpr double max_goal_moving_dist = 1.0;
  const double goal_moving_dist =
    tier4_autoware_utils::calcDistance2d(p.path.points.back(), prev_path_points_ptr_->back());
  if (goal_moving_dist < max_goal_moving_dist) {
    return false;
  }

  return true;
}

bool Obstacle_avoidance_planner::isEgoNearToPrevTrajectory(const AC_ROS::geometry_msgs::msg::Pose & ego_pose)
{
  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  const auto & traj_points = prev_optimal_trajs_ptr_->model_predictive_trajectory;

  const auto resampled_traj_points =
    resampleTrajectoryPoints(traj_points, traj_param_.delta_arc_length_for_trajectory);
  const auto opt_nearest_idx = motion_utils::findNearestIndex(
    resampled_traj_points, ego_pose, traj_param_.delta_dist_threshold_for_closest_point,
    traj_param_.delta_yaw_threshold_for_closest_point);

  if (!opt_nearest_idx) {
    return false;
  }
  return true;
}

Trajectories Obstacle_avoidance_planner::optimizeTrajectory(
  const PlannerData & planner_data, const CVMaps & cv_maps)
{
  stop_watch_.tic(__func__);
  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  const auto & p = planner_data;

  if (skip_optimization_) {
    const auto traj = points_utils::convertToTrajectoryPoints(p.path.points);
    Trajectories trajs;
    trajs.smoothed_trajectory = traj;
    trajs.model_predictive_trajectory = traj;
    return trajs;
  }

  // EB: smooth trajectory if enable_pre_smoothing is true
  const auto eb_traj = [&]() -> boost::optional<std::vector<TrajectoryPoint>> {
    if (enable_pre_smoothing_) {
      return eb_path_optimizer_ptr_->getEBTrajectory(
        p.ego_pose, p.path, prev_optimal_trajs_ptr_, p.ego_vel, debug_data_);
    }
    return points_utils::convertToTrajectoryPoints(p.path.points);
  }();
  if (!eb_traj) {
    return getPrevTrajs(p.path.points);
  }

  // NOTE: Elastic band sometimes diverges with status = "OSQP_SOLVED".
  constexpr double max_path_change_diff = 1.0e4;
  for (size_t i = 0; i < eb_traj->size(); ++i) {
    const auto & eb_pos = eb_traj->at(i).pose.position;
    const auto & path_pos = p.path.points.at(std::min(i, p.path.points.size() - 1)).pose.position;

    const double diff_x = eb_pos.x - path_pos.x;
    const double diff_y = eb_pos.y - path_pos.y;
    if (max_path_change_diff < std::abs(diff_x) || max_path_change_diff < std::abs(diff_y)) {
      return getPrevTrajs(p.path.points);
    }
  }

  // EB has to be solved twice before solving MPT with fixed points
  // since the result of EB is likely to change with/without fixing (1st/2nd EB)
  // that makes MPT fixing points worse.
  if (eb_solved_count_ < 2) {
    eb_solved_count_++;

    if (prev_optimal_trajs_ptr_) {
      prev_optimal_trajs_ptr_->model_predictive_trajectory.clear();
      prev_optimal_trajs_ptr_->mpt_ref_points.clear();
    }
  }

  // MPT: optimize trajectory to be kinematically feasible and collision free
  const auto mpt_trajs = mpt_optimizer_ptr_->getModelPredictiveTrajectory(
    enable_avoidance_, eb_traj.get(), p.path.points, prev_optimal_trajs_ptr_, cv_maps, p.ego_pose,
    p.ego_vel, debug_data_);
  if (!mpt_trajs) {
    return getPrevTrajs(p.path.points);
  }

  // make trajectories, which has all optimized trajectories information
  Trajectories trajs;
  trajs.smoothed_trajectory = eb_traj.get();
  trajs.mpt_ref_points = mpt_trajs.get().ref_points;
  trajs.model_predictive_trajectory = mpt_trajs.get().mpt;

  // debug data
  debug_data_.mpt_traj = mpt_trajs.get().mpt;
  debug_data_.mpt_ref_traj = points_utils::convertToTrajectoryPoints(mpt_trajs.get().ref_points);
  debug_data_.eb_traj = eb_traj.get();

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
  return trajs;
}

Trajectories Obstacle_avoidance_planner::getPrevTrajs(
  const std::vector<PathPoint> & path_points) const
{
  if (prev_optimal_trajs_ptr_) {
    return *prev_optimal_trajs_ptr_;
  }

  const auto traj = points_utils::convertToTrajectoryPoints(path_points);
  Trajectories trajs;
  trajs.smoothed_trajectory = traj;
  trajs.model_predictive_trajectory = traj;
  return trajs;
}

void Obstacle_avoidance_planner::calcVelocity(
  const std::vector<PathPoint> & path_points, std::vector<TrajectoryPoint> & traj_points)
{
  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  for (size_t i = 0; i < traj_points.size(); i++) {
    const size_t nearest_seg_idx = findNearestSegmentIndexWithSoftYawConstraints(
      path_points, traj_points.at(i).pose, traj_param_.delta_dist_threshold_for_closest_point,
      traj_param_.delta_yaw_threshold_for_closest_point);

    // add this line not to exceed max index size
    const size_t max_idx = std::min(nearest_seg_idx + 1, path_points.size() - 1);
    // NOTE: std::max, not std::min, is used here since traj_points' sampling width may be longer
    // than path_points' sampling width. A zero velocity point is guaranteed to be inserted in an
    // output trajectory in the alignVelocity function
    traj_points.at(i).longitudinal_velocity_mps = std::max(
      path_points.at(nearest_seg_idx).longitudinal_velocity_mps,
      path_points.at(max_idx).longitudinal_velocity_mps);
  }
}

void Obstacle_avoidance_planner::insertZeroVelocityOutsideDrivableArea(
  const PlannerData & planner_data, std::vector<TrajectoryPoint> & traj_points,
  const CVMaps & cv_maps)
{
  if (traj_points.empty()) {
    return;
  }

  stop_watch_.tic(__func__);

  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  const auto & map_info = cv_maps.map_info;
  const auto & road_clearance_map = cv_maps.clearance_map;

  const size_t nearest_idx = findEgoNearestIndex(traj_points, planner_data.ego_pose);

  // NOTE: Some end trajectory points will be ignored to check if outside the drivable area
  //       since these points might be outside drivable area if only end reference points have high
  //       curvature.
  const size_t end_idx = [&]() {
    const size_t enough_long_points_num =
      static_cast<size_t>(traj_param_.num_sampling_points * 0.7);
    constexpr size_t end_ignored_points_num = 5;
    if (traj_points.size() > enough_long_points_num) {
      return std::max(static_cast<size_t>(0), traj_points.size() - end_ignored_points_num);
    }
    return traj_points.size();
  }();

  for (size_t i = nearest_idx; i < end_idx; ++i) {
    const auto & traj_point = traj_points.at(i);

    // calculate the first point being outside drivable area
    const bool is_outside = cv_drivable_area_utils::isOutsideDrivableAreaFromRectangleFootprint(
      traj_point, road_clearance_map, map_info, vehicle_param_);

    // only insert zero velocity to the first point outside drivable area
    if (is_outside) {
      traj_points[i].longitudinal_velocity_mps = 0.0;
      debug_data_.stop_pose_by_drivable_area = traj_points[i].pose;

      // NOTE: traj_points does not have valid z for efficient calculation of trajectory
      if (!planner_data.path.points.empty()) {
        const size_t path_idx =
          motion_utils::findNearestIndex(planner_data.path.points, traj_points[i].pose.position);
        debug_data_.stop_pose_by_drivable_area->position.z =
          planner_data.path.points.at(path_idx).pose.position.z;
      }
      break;
    }
  }

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
}

void Obstacle_avoidance_planner::publishDebugDataInOptimization(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & traj_points)
{
  stop_watch_.tic(__func__);
  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  const auto & p = planner_data;

  {  // publish trajectories
    const auto debug_eb_traj = createTrajectory(debug_data_.eb_traj, p.path.header);
    // debug_eb_traj_pub_->publish(debug_eb_traj);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory debug_eb_traj_msg;
    debug_eb_traj_msg.header = debug_eb_traj.header;
    debug_eb_traj_msg.points = debug_eb_traj.points;
    m_debug_eb_traj_pubProvider.sendEvent(&debug_eb_traj_msg);

    const auto debug_mpt_fixed_traj = createTrajectory(debug_data_.mpt_fixed_traj, p.path.header);
    // debug_mpt_fixed_traj_pub_->publish(debug_mpt_fixed_traj);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory debug_mpt_fixed_traj_msg;
    debug_mpt_fixed_traj_msg.header = debug_mpt_fixed_traj.header;
    debug_mpt_fixed_traj_msg.points = debug_mpt_fixed_traj.points;
    m_debug_mpt_fixed_traj_pubProvider.sendEvent(&debug_mpt_fixed_traj_msg);

    const auto debug_mpt_ref_traj = createTrajectory(debug_data_.mpt_ref_traj, p.path.header);
    // debug_mpt_ref_traj_pub_->publish(debug_mpt_ref_traj);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory debug_mpt_ref_traj_msg;
    debug_mpt_ref_traj_msg.header = debug_mpt_ref_traj.header;
    debug_mpt_ref_traj_msg.points = debug_mpt_ref_traj.points;
    m_debug_mpt_ref_traj_pubProvider.sendEvent(&debug_mpt_ref_traj_msg);

    const auto debug_mpt_traj = createTrajectory(debug_data_.mpt_traj, p.path.header);
    // debug_mpt_traj_pub_->publish(debug_mpt_traj);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory debug_mpt_traj_msg;
    debug_mpt_traj_msg.header = debug_mpt_traj.header;
    debug_mpt_traj_msg.points = debug_mpt_traj.points;
    m_debug_mpt_traj_pubProvider.sendEvent(&debug_mpt_traj_msg);
  }

  {  // publish markers
    if (is_publishing_debug_visualization_marker_) {
      stop_watch_.tic("getDebugVisualizationMarker");
      const auto & debug_marker =
        debug_utils::getDebugVisualizationMarker(debug_data_, traj_points, vehicle_param_, false);
      debug_data_.msg_stream << "      getDebugVisualizationMarker:= "
                             << stop_watch_.toc("getDebugVisualizationMarker") << " [ms]\n";

      stop_watch_.tic("publishDebugVisualizationMarker");
    //   debug_markers_pub_->publish(debug_marker);
      ACRT::visualization_msgs::msg::MarkerArray debug_marker_msg;
      debug_marker_msg.markers = debug_marker.markers;
      m_debug_markers_pubProvider.sendEvent(&debug_marker_msg);

      debug_data_.msg_stream << "      publishDebugVisualizationMarker:= "
                             << stop_watch_.toc("publishDebugVisualizationMarker") << " [ms]\n";

      stop_watch_.tic("getDebugVisualizationWallMarker");
      const auto & debug_wall_marker =
        debug_utils::getDebugVisualizationWallMarker(debug_data_, vehicle_param_);
      debug_data_.msg_stream << "      getDebugVisualizationWallMarker:= "
                             << stop_watch_.toc("getDebugVisualizationWallMarker") << " [ms]\n";

      stop_watch_.tic("publishDebugVisualizationWallMarker");
    //   debug_wall_markers_pub_->publish(debug_wall_marker);
      ACRT::visualization_msgs::msg::MarkerArray debug_wall_marker_msg;
      debug_wall_marker_msg.markers = debug_wall_marker.markers;
      m_debug_wall_markers_pubProvider.sendEvent(&debug_wall_marker_msg);

      debug_data_.msg_stream << "      publishDebugVisualizationWallMarker:= "
                             << stop_watch_.toc("publishDebugVisualizationWallMarker") << " [ms]\n";
    }
  }

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
}

Trajectories Obstacle_avoidance_planner::makePrevTrajectories(
  const std::vector<PathPoint> & path_points, const Trajectories & trajs,
  const PlannerData & planner_data)
{
  stop_watch_.tic(__func__);

  const auto post_processed_smoothed_traj =
    generatePostProcessedTrajectory(path_points, trajs.smoothed_trajectory, planner_data);

  // TODO(murooka) generatePoseProcessedTrajectory may be too large
  Trajectories trajectories;
  trajectories.smoothed_trajectory = post_processed_smoothed_traj;
  trajectories.mpt_ref_points = trajs.mpt_ref_points;
  trajectories.model_predictive_trajectory = trajs.model_predictive_trajectory;

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";

  return trajectories;
}

std::vector<TrajectoryPoint> Obstacle_avoidance_planner::generatePostProcessedTrajectory(
  const std::vector<PathPoint> & path_points,
  const std::vector<TrajectoryPoint> & optimized_traj_points, const PlannerData & planner_data)
{
  stop_watch_.tic(__func__);

  std::vector<TrajectoryPoint> trajectory_points;
  if (path_points.empty()) {
    TrajectoryPoint tmp_point;
    tmp_point.pose = planner_data.ego_pose;
    tmp_point.longitudinal_velocity_mps = 0.0;
    trajectory_points.push_back(tmp_point);
    return trajectory_points;
  }
  if (optimized_traj_points.empty()) {
    trajectory_points = points_utils::convertToTrajectoryPoints(path_points);
    return trajectory_points;
  }

  // calculate extended trajectory that connects to optimized trajectory smoothly
  const auto extended_traj_points = getExtendedTrajectory(path_points, optimized_traj_points);

  // concat trajectories
  const auto full_traj_points =
    points_utils::concatTrajectory(optimized_traj_points, extended_traj_points);

  // NOTE: fine_traj_points has no velocity information
  const auto fine_traj_points = generateFineTrajectoryPoints(path_points, full_traj_points);

  const auto fine_traj_points_with_vel =
    alignVelocity(fine_traj_points, path_points, full_traj_points);

  debug_data_.msg_stream << "  " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
  return fine_traj_points_with_vel;
}

std::vector<TrajectoryPoint> Obstacle_avoidance_planner::getExtendedTrajectory(
  const std::vector<PathPoint> & path_points, const std::vector<TrajectoryPoint> & optimized_points)
{
  stop_watch_.tic(__func__);

  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  assert(!path_points.empty());

  const double accum_arc_length = motion_utils::calcArcLength(optimized_points);
  if (accum_arc_length > traj_param_.trajectory_length) {
    DebugLogThrottle(10000, "[Avoidance] Not extend trajectory");
    return std::vector<TrajectoryPoint>{};
  }

  // calculate end idx of optimized points on path points
  const auto opt_end_path_idx = motion_utils::findNearestIndex(
    path_points, optimized_points.back().pose, std::numeric_limits<double>::max(),
    traj_param_.delta_yaw_threshold_for_closest_point);
  if (!opt_end_path_idx) {
    DebugLogThrottle(10000, "[Avoidance] Not extend trajectory since could not find nearest idx from last opt point");
    return std::vector<TrajectoryPoint>{};
  }

  auto extended_traj_points = [&]() -> std::vector<TrajectoryPoint> {
    const size_t non_fixed_begin_path_idx = opt_end_path_idx.get();
    const size_t non_fixed_end_path_idx = points_utils::findForwardIndex(
      path_points, non_fixed_begin_path_idx, traj_param_.non_fixed_trajectory_length);

    if (
      non_fixed_begin_path_idx == path_points.size() - 1 ||
      non_fixed_begin_path_idx == non_fixed_end_path_idx) {
      if (points_utils::isNearLastPathPoint(
            optimized_points.back(), path_points, traj_param_.max_dist_for_extending_end_point,
            traj_param_.delta_yaw_threshold_for_closest_point)) {
        return std::vector<TrajectoryPoint>{};
      }
      const auto last_traj_point = points_utils::convertToTrajectoryPoint(path_points.back());
      return std::vector<TrajectoryPoint>{last_traj_point};
    } else if (non_fixed_end_path_idx == path_points.size() - 1) {
      // no need to connect smoothly since extended trajectory length is short enough
      const auto last_traj_point = points_utils::convertToTrajectoryPoint(path_points.back());
      return std::vector<TrajectoryPoint>{last_traj_point};
    }

    // define non_fixed/fixed_traj_points
    const auto begin_point = optimized_points.back();
    const auto end_point =
      points_utils::convertToTrajectoryPoint(path_points.at(non_fixed_end_path_idx));
    const std::vector<TrajectoryPoint> non_fixed_traj_points{begin_point, end_point};
    const std::vector<PathPoint> fixed_path_points{
      path_points.begin() + non_fixed_end_path_idx + 1, path_points.end()};
    const auto fixed_traj_points = points_utils::convertToTrajectoryPoints(fixed_path_points);

    // spline interpolation to two traj points with end diff constraints
    const double begin_yaw = tf2::getYaw(begin_point.pose.orientation);
    const double end_yaw = tf2::getYaw(end_point.pose.orientation);
    const auto interpolated_non_fixed_traj_points =
      interpolation_utils::getConnectedInterpolatedPoints(
        non_fixed_traj_points, eb_param_.delta_arc_length_for_eb, begin_yaw, end_yaw);

    // concat interpolated_non_fixed and fixed traj points
    auto extended_points = interpolated_non_fixed_traj_points;
    extended_points.insert(
      extended_points.end(), fixed_traj_points.begin(), fixed_traj_points.end());

    debug_data_.extended_non_fixed_traj = interpolated_non_fixed_traj_points;
    debug_data_.extended_fixed_traj = fixed_traj_points;

    return extended_points;
  }();

  // NOTE: Extended points will be concatenated with optimized points.
  //       Then, minimum velocity of each point is chosen from concatenated points or path points
  //       since optimized points has zero velocity outside drivable area
  constexpr double large_velocity = 1e4;
  for (auto & point : extended_traj_points) {
    point.longitudinal_velocity_mps = large_velocity;
  }

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
  return extended_traj_points;
}

std::vector<TrajectoryPoint> Obstacle_avoidance_planner::generateFineTrajectoryPoints(
  const std::vector<PathPoint> & path_points,
  const std::vector<TrajectoryPoint> & traj_points)
{
  stop_watch_.tic(__func__);

  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  // interpolate x and y
  auto interpolated_traj_points = interpolation_utils::getInterpolatedTrajectoryPoints(
    traj_points, traj_param_.delta_arc_length_for_trajectory);

  // calculate yaw from x and y
  // NOTE: We do not use spline interpolation to yaw in behavior path since the yaw is unstable.
  //       Currently this implementation is removed since this calculation is heavy (~20ms)
  // fillYawInTrajectoryPoint(interpolated_traj_points);

  // compensate last pose
  points_utils::compensateLastPose(
    path_points.back(), interpolated_traj_points, traj_param_.max_dist_for_extending_end_point,
    traj_param_.delta_yaw_threshold_for_closest_point);

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";

  return interpolated_traj_points;
}

std::vector<TrajectoryPoint> Obstacle_avoidance_planner::alignVelocity(
  const std::vector<TrajectoryPoint> & fine_traj_points, const std::vector<PathPoint> & path_points,
  const std::vector<TrajectoryPoint> & traj_points)
{
  stop_watch_.tic(__func__);

  bool is_param_changed = IsParamChanged();
  if (is_param_changed) {
    // std::cout << "is_param_changed = " << is_param_changed << std::endl;
    onParam();
  }

  // insert zero velocity path index, and get optional zero_vel_path_idx
  const auto path_zero_vel_info =
    [&]() -> std::pair<std::vector<TrajectoryPoint>, boost::optional<size_t>> {
    const auto opt_path_zero_vel_idx = motion_utils::searchZeroVelocityIndex(path_points);
    if (opt_path_zero_vel_idx) {
      const auto & zero_vel_path_point = path_points.at(opt_path_zero_vel_idx.get());
      const auto opt_traj_seg_idx = motion_utils::findNearestSegmentIndex(
        fine_traj_points, zero_vel_path_point.pose, std::numeric_limits<double>::max(),
        traj_param_.delta_yaw_threshold_for_closest_point);
      if (opt_traj_seg_idx) {
        const auto interpolated_pose =
          lerpPose(fine_traj_points, zero_vel_path_point.pose.position, opt_traj_seg_idx.get());
        if (interpolated_pose) {
          TrajectoryPoint zero_vel_traj_point;
          zero_vel_traj_point.pose = interpolated_pose.get();
          zero_vel_traj_point.longitudinal_velocity_mps =
            zero_vel_path_point.longitudinal_velocity_mps;

          if (
            tier4_autoware_utils::calcDistance2d(
              fine_traj_points.at(opt_traj_seg_idx.get()).pose, zero_vel_traj_point.pose) < 1e-3) {
            return {fine_traj_points, opt_traj_seg_idx.get()};
          } else if (
            tier4_autoware_utils::calcDistance2d(
              fine_traj_points.at(opt_traj_seg_idx.get() + 1).pose, zero_vel_traj_point.pose) <
            1e-3) {
            return {fine_traj_points, opt_traj_seg_idx.get() + 1};
          }

          auto fine_traj_points_with_zero_vel = fine_traj_points;
          fine_traj_points_with_zero_vel.insert(
            fine_traj_points_with_zero_vel.begin() + opt_traj_seg_idx.get() + 1,
            zero_vel_traj_point);
          return {fine_traj_points_with_zero_vel, opt_traj_seg_idx.get() + 1};
        }
      }
    }

    return {fine_traj_points, {}};
  }();
  const auto fine_traj_points_with_path_zero_vel = path_zero_vel_info.first;
  const auto opt_zero_vel_path_idx = path_zero_vel_info.second;

  // search zero velocity index of fine_traj_points
  const size_t zero_vel_fine_traj_idx = [&]() {
    // zero velocity for being outside drivable area
    const size_t zero_vel_traj_idx = searchExtendedZeroVelocityIndex(
      fine_traj_points_with_path_zero_vel, traj_points,
      traj_param_.delta_yaw_threshold_for_closest_point);

    // zero velocity in path points
    if (opt_zero_vel_path_idx) {
      return std::min(opt_zero_vel_path_idx.get(), zero_vel_traj_idx);
    }
    return zero_vel_traj_idx;
  }();

  // interpolate z and velocity
  auto fine_traj_points_with_vel = fine_traj_points_with_path_zero_vel;
  size_t prev_begin_idx = 0;
  for (size_t i = 0; i < fine_traj_points_with_vel.size(); ++i) {
    auto truncated_points = points_utils::clipForwardPoints(path_points, prev_begin_idx, 5.0);
    if (truncated_points.size() < 2) {
      // NOTE: At least, two points must be contained in truncated_points
      truncated_points = std::vector<PathPoint>(
        path_points.begin() + prev_begin_idx,
        path_points.begin() + std::min(path_points.size(), prev_begin_idx + 2));
    }

    const auto & target_pose = fine_traj_points_with_vel[i].pose;
    const size_t closest_seg_idx = findNearestSegmentIndexWithSoftYawConstraints(
      truncated_points, target_pose, traj_param_.delta_dist_threshold_for_closest_point,
      traj_param_.delta_yaw_threshold_for_closest_point);

    // lerp z
    fine_traj_points_with_vel[i].pose.position.z =
      lerpPoseZ(truncated_points, target_pose.position, closest_seg_idx);

    // lerp vx
    const double target_vel = lerpTwistX(truncated_points, target_pose.position, closest_seg_idx);

    if (i >= zero_vel_fine_traj_idx) {
      fine_traj_points_with_vel[i].longitudinal_velocity_mps = 0.0;
    } else {
      fine_traj_points_with_vel[i].longitudinal_velocity_mps = target_vel;
    }

    // NOTE: closest_seg_idx is for the clipped trajectory. This operation must be "+=".
    prev_begin_idx += closest_seg_idx;
  }

  debug_data_.msg_stream << "    " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
  return fine_traj_points_with_vel;
}

void Obstacle_avoidance_planner::publishDebugDataInMain(const Path & path)
{
  stop_watch_.tic(__func__);

  {  // publish trajectories
    const auto debug_extended_fixed_traj =
      createTrajectory(debug_data_.extended_fixed_traj, path.header);
    // debug_extended_fixed_traj_pub_->publish(debug_extended_fixed_traj);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory debug_extended_fixed_traj_msg;
    debug_extended_fixed_traj_msg.header = debug_extended_fixed_traj.header;
    debug_extended_fixed_traj_msg.points = debug_extended_fixed_traj.points;
    m_debug_extended_fixed_traj_pubProvider.sendEvent(&debug_extended_fixed_traj_msg);

    const auto debug_extended_non_fixed_traj =
      createTrajectory(debug_data_.extended_non_fixed_traj, path.header);
    // debug_extended_non_fixed_traj_pub_->publish(debug_extended_non_fixed_traj);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory debug_extended_non_fixed_traj_msg;
    debug_extended_non_fixed_traj_msg.header = debug_extended_non_fixed_traj.header;
    debug_extended_non_fixed_traj_msg.points = debug_extended_non_fixed_traj.points;
    m_debug_extended_non_fixed_traj_pubProvider.sendEvent(&debug_extended_non_fixed_traj_msg);
  }

  {  // publish clearance map
    stop_watch_.tic("publishClearanceMap");

    // if (is_publishing_area_with_objects_) {  // false
    if (true) {  // false
    const auto debug_area_with_objects = debug_utils::getDebugCostmap(debug_data_.area_with_objects_map, path.drivable_area);
    ACRT::nav_msgs::msg::OccupancyGrid debug_area_with_objects_msg;
    debug_area_with_objects_msg.header = debug_area_with_objects.header;
    debug_area_with_objects_msg.info = debug_area_with_objects.info;
    debug_area_with_objects_msg.data = debug_area_with_objects.data;
    m_debug_area_with_objects_pubProvider.sendEvent(&debug_area_with_objects_msg);
    }
    // if (is_publishing_object_clearance_map_) {  // false
    if (true) {  // false
    //   debug_object_clearance_map_pub_->publish(
    //     debug_utils::getDebugCostmap(debug_data_.only_object_clearance_map, path.drivable_area));
    const auto debug_object_clearance_map = debug_utils::getDebugCostmap(debug_data_.only_object_clearance_map, path.drivable_area);
    ACRT::nav_msgs::msg::OccupancyGrid debug_object_clearance_map_msg;
    debug_object_clearance_map_msg.header = debug_object_clearance_map.header;
    debug_object_clearance_map_msg.info = debug_object_clearance_map.info;
    debug_object_clearance_map_msg.data = debug_object_clearance_map.data;
    m_debug_object_clearance_map_pubProvider.sendEvent(&debug_object_clearance_map_msg);
    }
    // if (is_publishing_clearance_map_) {  // true
    if (true) {  // true
    //   debug_clearance_map_pub_->publish(
    //     debug_utils::getDebugCostmap(debug_data_.clearance_map, path.drivable_area));
    const auto debug_clearance_map = debug_utils::getDebugCostmap(debug_data_.clearance_map, path.drivable_area);
    ACRT::nav_msgs::msg::OccupancyGrid debug_clearance_map_msg;
    debug_clearance_map_msg.header = debug_clearance_map.header;
    debug_clearance_map_msg.info = debug_clearance_map.info;
    debug_clearance_map_msg.data = debug_clearance_map.data;
    m_debug_clearance_map_pubProvider.sendEvent(&debug_clearance_map_msg);
    }
    debug_data_.msg_stream << "    getDebugCostMap * 3:= " << stop_watch_.toc("publishClearanceMap")
                           << " [ms]\n";
  }

  debug_data_.msg_stream << "  " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
}

//Export the runnable(Obstacle_avoidance_planner) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Obstacle_avoidance_planner)


}
}