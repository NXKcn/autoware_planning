// Copyright 2022 TIER IV, Inc.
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

#ifndef OBSTACLE_VELOCITY_LIMITER__COMMON_STRUCTS_H_
#define OBSTACLE_VELOCITY_LIMITER__COMMON_STRUCTS_H_

#include "tier4_autoware_utils/tier4_autoware_utils.h"

#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"
#include "visualization_msgs.h"

#include <boost/optional.hpp>

#include <string>
#include <vector>

namespace wch_design
{
namespace planning
{
  
using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath;
using AC_ROS::autoware_auto_perception_msgs::msg::Shape;

using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification_Constants::CAR;
using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification_Constants::TRUCK;
using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification_Constants::BUS;
using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification_Constants::MOTORCYCLE;


namespace
{
std::string toHexString(const AC_ROS::unique_identifier_msgs::msg::UUID & id)
{
  std::stringstream ss;
  for (auto i = 0; i < 16; ++i) {
    ss << std::hex << std::setfill('0') << std::setw(2) << +id.uuid[i];
  }
  return ss.str();
}
}  // namespace

struct TargetOncomingVehicle
{
  TargetOncomingVehicle(
    const AC_ROS::builtin_interfaces::msg::Time & arg_time_stamp, const PredictedObject & object,
    const double aligned_velocity,
    const std::vector<AC_ROS::geometry_msgs::msg::PointStamped> & arg_collision_points, double arg_lateral_offset)
  {
    time_stamp = arg_time_stamp;
    orientation_reliable = true;
    pose = object.kinematics.initial_pose_with_covariance.pose;
    velocity_reliable = true;
    velocity = aligned_velocity;
    is_classified = true;
    classification = object.classification.at(0);
    uuid = toHexString(object.object_id);
    lateral_offset = arg_lateral_offset;

    predicted_paths.clear();
    for (const auto & path : object.kinematics.predicted_paths) {
      predicted_paths.push_back(path);
    }

    collision_points = arg_collision_points;
    has_stopped = false;
  }

  AC_ROS::builtin_interfaces::msg::Time time_stamp;
  bool orientation_reliable;
  AC_ROS::geometry_msgs::msg::Pose pose;
  bool velocity_reliable;
  float velocity;
  bool is_classified;
  ObjectClassification classification;
  std::string uuid;
  double lateral_offset;
  std::vector<PredictedPath> predicted_paths;
  std::vector<AC_ROS::geometry_msgs::msg::PointStamped> collision_points;
  bool has_stopped;
};

struct TargetObstacle
{
  TargetObstacle(
    const AC_ROS::builtin_interfaces::msg::Time & arg_time_stamp, const PredictedObject & object,
    const double aligned_velocity,
    const std::vector<AC_ROS::geometry_msgs::msg::PointStamped> & arg_collision_points)
  {
    time_stamp = arg_time_stamp;
    orientation_reliable = true;
    pose = object.kinematics.initial_pose_with_covariance.pose;
    velocity_reliable = true;
    velocity = aligned_velocity;
    is_classified = true;
    classification = object.classification.at(0);
    uuid = toHexString(object.object_id);

    predicted_paths.clear();
    for (const auto & path : object.kinematics.predicted_paths) {
      predicted_paths.push_back(path);
    }

    collision_points = arg_collision_points;
    has_stopped = false;
  }

  AC_ROS::builtin_interfaces::msg::Time time_stamp;
  bool orientation_reliable;
  AC_ROS::geometry_msgs::msg::Pose pose;
  bool velocity_reliable;
  float velocity;
  bool is_classified;
  ObjectClassification classification;
  std::string uuid;
  std::vector<PredictedPath> predicted_paths;
  std::vector<AC_ROS::geometry_msgs::msg::PointStamped> collision_points;
  bool has_stopped;
};

struct ObstacleCruisePlannerData
{
  AC_ROS::builtin_interfaces::msg::Time current_time;
  AC_ROS::autoware_auto_planning_msgs::msg::Trajectory traj;
  AC_ROS::geometry_msgs::msg::Pose current_pose;
  double current_vel;
  double current_acc;
  std::vector<TargetObstacle> target_obstacles;
  bool is_driving_forward;

};

struct LongitudinalInfo
{
  double max_accel;
  double min_accel;
  double max_jerk;
  double min_jerk;
  double limit_max_accel;
  double limit_min_accel;
  double limit_max_jerk;
  double limit_min_jerk;
  double idling_time;
  double min_ego_accel_for_rss;
  double min_object_accel_for_rss;
  double safe_distance_margin;
  double terminal_safe_distance_margin;
};

struct DebugData
{
  std::vector<PredictedObject> intentionally_ignored_obstacles;
  std::vector<TargetObstacle> obstacles_to_stop;
  std::vector<TargetObstacle> obstacles_to_cruise;
  AC_ROS::visualization_msgs::msg::MarkerArray stop_wall_marker;
  AC_ROS::visualization_msgs::msg::MarkerArray cruise_wall_marker;
  std::vector<tier4_autoware_utils::Polygon2d> detection_polygons;
  std::vector<AC_ROS::geometry_msgs::msg::Point> collision_points;
};

struct EgoNearestParam
{
  EgoNearestParam(const double arg_dist_threshold, const double arg_yaw_threshold)
    : dist_threshold(arg_dist_threshold), yaw_threshold(arg_yaw_threshold)
  {
  }

  double dist_threshold;
  double yaw_threshold;
};

}  // namespace planning
}  // namespace wch_design

#endif  // OBSTACLE_VELOCITY_LIMITER__COMMON_STRUCTS_H_