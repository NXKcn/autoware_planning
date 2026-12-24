// Copyright 2025 AutoCore
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include "obstacle_avoidance_plannerBase.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include "motion_utils/trajectory/trajectory.h"
#include "obstacle_avoidance_planner/common_structs.h"
#include "obstacle_avoidance_planner/costmap_generator.h"
#include "obstacle_avoidance_planner/eb_path_optimizer.h"
#include "obstacle_avoidance_planner/mpt_optimizer.h"
#include "opencv2/core.hpp"

#include "tier4_autoware_utils/ros/self_pose_listener.h"
#include "tier4_autoware_utils/system/stop_watch.h"
#include <transform_frame_ac/tf2/utils.h>
#include <time_utils/time_utils.h>
#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"
#include "nav_msgs.h"
#include "tier4_debug_msgs.h"
#include "tier4_planning_msgs.h"
#include "visualization_msgs.h"

#include "boost/optional.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_planning_msgs::msg::Path;
using AC_ROS::autoware_auto_planning_msgs::msg::PathPoint;
using AC_ROS::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using AC_ROS::nav_msgs::msg::OccupancyGrid;
using AC_ROS::nav_msgs::msg::Odometry;
using AC_ROS::builtin_interfaces::msg::Time;
// from autoware

#define PARAM_SPACE "planning__obstacle_avoidance_planner"

using namespace acfw::rte;
using namespace transform_frame_ac;
using namespace migration_utils;

namespace
{
template <typename T>
boost::optional<AC_ROS::geometry_msgs::msg::Pose> lerpPose(
  const T & points, const AC_ROS::geometry_msgs::msg::Point & target_pos, const size_t closest_seg_idx)
{
  constexpr double epsilon = 1e-6;

  const double closest_to_target_dist =
    motion_utils::calcSignedArcLength(points, closest_seg_idx, target_pos);
  double seg_dist = 0.0;
  if (points.size() == closest_seg_idx + 1){
    seg_dist = 0.0;
    return {};
  }else{
    seg_dist = motion_utils::calcSignedArcLength(points, closest_seg_idx, closest_seg_idx + 1);
  }
  const auto & closest_pose = points[closest_seg_idx].pose;
  const auto & next_pose = points[closest_seg_idx + 1].pose;

  AC_ROS::geometry_msgs::msg::Pose interpolated_pose;
  if (std::abs(seg_dist) < epsilon) {
    interpolated_pose.position.x = next_pose.position.x;
    interpolated_pose.position.y = next_pose.position.y;
    interpolated_pose.position.z = next_pose.position.z;
    interpolated_pose.orientation = next_pose.orientation;
  } else {
    const double ratio = closest_to_target_dist / seg_dist;
    if (ratio < 0 || 1 < ratio) {
      return {};
    }

    interpolated_pose.position.x =
      interpolation::lerp(closest_pose.position.x, next_pose.position.x, ratio);
    interpolated_pose.position.y =
      interpolation::lerp(closest_pose.position.y, next_pose.position.y, ratio);
    interpolated_pose.position.z =
      interpolation::lerp(closest_pose.position.z, next_pose.position.z, ratio);

    const double closest_yaw = tf2::getYaw(closest_pose.orientation);
    const double next_yaw = tf2::getYaw(next_pose.orientation);
    const double interpolated_yaw = interpolation::lerp(closest_yaw, next_yaw, ratio);
    interpolated_pose.orientation = tier4_autoware_utils::createQuaternionFromYaw(interpolated_yaw);
  }
  return interpolated_pose;
}

template <typename T>
double lerpTwistX(
  const T & points, const AC_ROS::geometry_msgs::msg::Point & target_pos, const size_t closest_seg_idx)
{
  if (points.size() == 1) {
    return points.at(0).longitudinal_velocity_mps;
  }

  constexpr double epsilon = 1e-6;

  const double closest_to_target_dist =
    motion_utils::calcSignedArcLength(points, closest_seg_idx, target_pos);
  const double seg_dist =
    motion_utils::calcSignedArcLength(points, closest_seg_idx, closest_seg_idx + 1);

  const double closest_vel = points[closest_seg_idx].longitudinal_velocity_mps;
  const double next_vel = points[closest_seg_idx + 1].longitudinal_velocity_mps;

  if (std::abs(seg_dist) < epsilon) {
    return next_vel;
  }

  const double ratio = std::min(1.0, std::max(0.0, closest_to_target_dist / seg_dist));
  return interpolation::lerp(closest_vel, next_vel, ratio);
}

template <typename T>
double lerpPoseZ(
  const T & points, const AC_ROS::geometry_msgs::msg::Point & target_pos, const size_t closest_seg_idx)
{
  if (points.size() == 1) {
    return points.at(0).pose.position.z;
  }

  constexpr double epsilon = 1e-6;

  const double closest_to_target_dist =
    motion_utils::calcSignedArcLength(points, closest_seg_idx, target_pos);
  const double seg_dist =
    motion_utils::calcSignedArcLength(points, closest_seg_idx, closest_seg_idx + 1);

  const double closest_z = points[closest_seg_idx].pose.position.z;
  const double next_z = points[closest_seg_idx + 1].pose.position.z;

  return std::abs(seg_dist) < epsilon
           ? next_z
           : interpolation::lerp(closest_z, next_z, closest_to_target_dist / seg_dist);
}
}  // namespace

namespace wch_design
{
namespace planning
{

class Obstacle_avoidance_planner : public Obstacle_avoidance_plannerBase
{
public:
    struct PlannerData
    {
      Path path;
      AC_ROS::geometry_msgs::msg::Pose ego_pose;
      double ego_vel;
      std::vector<PredictedObject> objects;
    };

    using Obstacle_avoidance_plannerBase::Obstacle_avoidance_plannerBase;

    ~Obstacle_avoidance_planner() noexcept = default;

    bool init() noexcept override;

private:
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_OBSTACLE_AVOIDANCE_PLANNER()

private:
  void onParam();
  bool IsParamChanged();

  // functions
  void resetPlanning();
  void resetPrevOptimization();
  std::vector<TrajectoryPoint> generateOptimizedTrajectory(const PlannerData & planner_data);

  // functions for replan
  bool checkReplan(const PlannerData & planner_data);
  bool isPathShapeChanged(const PlannerData & planner_data);
  bool isPathGoalChanged(const PlannerData & planner_data);
  bool isEgoNearToPrevTrajectory(const AC_ROS::geometry_msgs::msg::Pose & ego_pose);

  Trajectory generateTrajectory(const PlannerData & planner_data);

  Trajectories optimizeTrajectory(const PlannerData & planner_data, const CVMaps & cv_maps);

  Trajectories getPrevTrajs(const std::vector<PathPoint> & path_points) const;

  void calcVelocity(
    const std::vector<PathPoint> & path_points, std::vector<TrajectoryPoint> & traj_points);

  void insertZeroVelocityOutsideDrivableArea(
    const PlannerData & planner_data, std::vector<TrajectoryPoint> & traj_points,
    const CVMaps & cv_maps);

  void publishDebugDataInOptimization(
    const PlannerData & planner_data, const std::vector<TrajectoryPoint> & traj_points);

  Trajectories makePrevTrajectories(
    const std::vector<PathPoint> & path_points, const Trajectories & trajs,
    const PlannerData & planner_data);

  std::vector<TrajectoryPoint> generatePostProcessedTrajectory(
    const std::vector<PathPoint> & path_points,
    const std::vector<TrajectoryPoint> & merged_optimized_points, const PlannerData & planner_data);

  std::vector<TrajectoryPoint> getExtendedTrajectory(
    const std::vector<PathPoint> & path_points,
    const std::vector<TrajectoryPoint> & optimized_points);

  std::vector<TrajectoryPoint> generateFineTrajectoryPoints(
    const std::vector<PathPoint> & path_points,
    const std::vector<TrajectoryPoint> & traj_points);

  std::vector<TrajectoryPoint> alignVelocity(
    const std::vector<TrajectoryPoint> & fine_traj_points,
    const std::vector<PathPoint> & path_points,
    const std::vector<TrajectoryPoint> & traj_points);

  void publishDebugDataInMain(const Path & path);

  template <class T>
  size_t findEgoNearestIndex(
    const std::vector<T> & points, const AC_ROS::geometry_msgs::msg::Pose & ego_pose)
  {
    return motion_utils::findFirstNearestIndexWithSoftConstraints(
      points, ego_pose, traj_param_.ego_nearest_dist_threshold,
      traj_param_.ego_nearest_yaw_threshold);
  }

private:
  int eb_solved_count_;
  bool is_driving_forward_{true};

    bool is_publishing_debug_visualization_marker_ = false;
    bool is_publishing_clearance_map_ = false;
    bool is_publishing_object_clearance_map_ = false;
    bool is_publishing_area_with_objects_ = false;
    bool is_showing_debug_info_ = false;
    bool is_showing_calculation_time_ = false;
    bool is_stopping_if_outside_drivable_area_ = false;
    bool enable_avoidance_ = false;
    bool enable_pre_smoothing_ = false;
    bool skip_optimization_ = false;
    bool reset_prev_optimization_ = false;

    // vehicle circles info for for mpt constraints
    std::string vehicle_circle_method_ = "uniform_circle";
    int vehicle_circle_num_for_calculation_ = 3;
    std::vector<double> vehicle_circle_radius_ratios_ = {0.8};

    // params for replan
    double max_path_shape_change_dist_for_replan_ = 5.0;
    double max_ego_moving_dist_for_replan_ = 1.0;
    double max_delta_time_sec_for_replan_ = 1.0;

    // core algorithm
    std::unique_ptr<CostmapGenerator> costmap_generator_ptr_;
    std::unique_ptr<EBPathOptimizer> eb_path_optimizer_ptr_;
    std::unique_ptr<MPTOptimizer> mpt_optimizer_ptr_;

    // params
    // traj_param_ params
    int num_sampling_points_ = 100;
    double trajectory_length_ = 200.0;
    double forward_fixing_min_distance_ = 5.0;
    double forward_fixing_min_time_ = 2.0;
    double backward_fixing_distance_ = 5.0;
    double delta_arc_length_for_trajectory_ = 1.0;
    double delta_dist_threshold_for_closest_point_ = 3.0;
    double delta_yaw_threshold_for_closest_point_ = 1.0;
    double delta_yaw_threshold_for_straight_ = 0.1;
    int num_fix_points_for_extending_ = 5;
    double max_dist_for_extending_end_point_ = 50.0;
    double non_fixed_trajectory_length_ = 50.0;
    bool enable_clipping_fixed_traj_ = false;
    // traj_param_ object
    double max_avoiding_ego_velocity_ms_ = 20.0;
    double max_avoiding_objects_velocity_ms_ = 20.0;
    bool is_avoiding_unknown_ = true;
    bool is_avoiding_car_ = true;
    bool is_avoiding_truck_ = true;
    bool is_avoiding_bus_ = true;
    bool is_avoiding_bicycle_ = true;
    bool is_avoiding_motorbike_ = true;
    bool is_avoiding_pedestrian_ = true;
    bool is_avoiding_animal_ = true;

    // traj_param_ego nearest search
    double ego_nearest_dist_threshold_ = 3.0;
    double ego_nearest_yaw_threshold_ = 1.0;

    TrajectoryParam traj_param_;

    // eb_param_ common
    int num_joint_buffer_points_ = 4;
    int num_offset_for_begin_idx_ = 4;
    double delta_arc_length_for_eb_ = 1.0;
    int num_sampling_points_for_eb_ = 50;

    // eb_param_ clearance
    double clearance_for_straight_line_ = 0.5;
    double clearance_for_joint_ = 0.5;
    double clearance_for_only_smoothing_ = 0.5;

    // eb_param_ qp
    int max_iteration_ = 1000;
    double eps_abs_ = 1e-8;
    double eps_rel_ = 1e-6;

    EBParam eb_param_;

    VehicleParam vehicle_param_;

    // mpt_param_ option
    bool plan_from_ego_ = false;
    double max_plan_from_ego_length_ = 50.0;
    bool steer_limit_constraint_ = true;
    bool fix_points_around_ego_ = true;
    bool enable_warm_start_ = true;
    bool enable_manual_warm_start_ = false;
    bool is_fixed_point_single_ = false;

    // mpt_param_ common
    int num_curvature_sampling_points_ = 5;
    double delta_arc_length_for_mpt_points_ = 1.0;

    // By default, optimization_center_offset will be vehicle_info.wheel_base *
    // 0.8 The 0.8 scale is adopted as it performed the best.
    const double default_wheelbase_ratio = 0.8;
    double optimization_center_offset_ = 2.232; // vehicle_param_.wheelbase * default_wheelbase_ratio

    // mpt_param_ bounds search
    std::vector<double> bounds_search_widths_ = {0.5, 0.5, 0.5, 0.5};

    // mpt_param_ collision free constraints
    bool l_inf_norm_ = false;
    bool soft_constraint_ = true;
    bool hard_constraint_ = false;
    // mpt_param_ clearance
    double hard_clearance_from_road_ = 0.5;
    double soft_clearance_from_road_ = 0.5;
    double soft_second_clearance_from_road_ = 0.5;
    double extra_desired_clearance_from_road_ = 0.5;
    double clearance_from_object_ = 0.5;

    // mpt_param_ weight
    double soft_avoidance_weight_ = 1.0;
    double soft_second_avoidance_weight_ = 1.0;
    double lat_error_weight_ = 1.0;
    double yaw_error_weight_ = 1.0;
    double yaw_error_rate_weight_ = 1.0;
    double steer_input_weight_ = 1.0;
    double steer_rate_weight_ = 1.0;
    double obstacle_avoid_lat_error_weight_ = 1.0;
    double obstacle_avoid_yaw_error_weight_ = 1.0;
    double obstacle_avoid_steer_input_weight_ = 1.0;
    double near_objects_length_ = 10.0;
    double terminal_lat_error_weight_ = 1.0;
    double terminal_yaw_error_weight_ = 1.0;
    double terminal_path_lat_error_weight_ = 1.0;
    double terminal_path_yaw_error_weight_ = 1.0;

    // mpt_param_ vehicle circles
    int vehicle_circles_uniform_circle_num_ = 3;
    double uniform_circle_radius_ratio_ = 0.8;
    int rear_drive_num_for_calculation_ = 2;
    double rear_drive_rear_radius_ratio_ = 0.8;
    double rear_drive_front_radius_ratio_ = 0.8;
    int bicycle_model_num_for_calculation_ = 2;
    double bicycle_model_rear_radius_ratio_ = 0.8;
    double bicycle_model_front_radius_ratio_ = 0.8;

    MPTParam mpt_param_;
    int mpt_visualize_sampling_num_ = 10;

  // variables for debug
  mutable DebugData debug_data_;
  mutable tier4_autoware_utils::StopWatch<
    std::chrono::milliseconds, std::chrono::microseconds, std::chrono::steady_clock>
    stop_watch_;

  // variables for subscribers
  std::unique_ptr<AC_ROS::geometry_msgs::msg::TwistStamped> current_twist_ptr_;
  std::unique_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> current_pose_ptr_;
  std::unique_ptr<PredictedObjects> objects_ptr_;

  // variables for previous information
  std::unique_ptr<AC_ROS::geometry_msgs::msg::Pose> prev_ego_pose_ptr_;
  std::unique_ptr<Trajectories> prev_optimal_trajs_ptr_;
  std::unique_ptr<std::vector<PathPoint>> prev_path_points_ptr_;
  std::unique_ptr<Time> prev_replanned_time_ptr_;
};

}  // namespace planning
}  // namespace wch_design