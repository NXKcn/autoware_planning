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

#ifndef OBSTACLE_VELOCITY_LIMITER__POLYGON_UTILS_H_
#define OBSTACLE_VELOCITY_LIMITER__POLYGON_UTILS_H_

#include "tier4_autoware_utils/tier4_autoware_utils.h"
#include "vehicle_info_util/vehicle_info_util.h"

#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"

#include <boost/geometry.hpp>
#include <boost/optional.hpp>

#include <limits>
#include <vector>

namespace wch_design
{
namespace planning
{

namespace polygon_utils
{
namespace bg = boost::geometry;
using tier4_autoware_utils::Point2d;
using tier4_autoware_utils::Polygon2d;

boost::optional<size_t> getCollisionIndex(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj,
  const std::vector<Polygon2d> & traj_polygons, const AC_ROS::geometry_msgs::msg::PoseStamped & obj_pose,
  const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape,
  std::vector<AC_ROS::geometry_msgs::msg::PointStamped> & collision_points,
  const double max_dist = std::numeric_limits<double>::max());

std::vector<AC_ROS::geometry_msgs::msg::PointStamped> getPoseCollisionPoints(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj,
  const std::vector<Polygon2d> & traj_polygons, const AC_ROS::geometry_msgs::msg::PoseStamped & obj_pose,
  const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape,
  const double vehicle_max_longitudinal_offset, const bool is_driving_forward,
  std::vector<size_t> & collision_index, const double max_dist);

std::vector<AC_ROS::geometry_msgs::msg::PointStamped> getCollisionPoints(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj,
  const std::vector<Polygon2d> & traj_polygons, const AC_ROS::std_msgs::msg::Header & obj_header,
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath & predicted_path,
  const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape, const AC_ROS::builtin_interfaces::msg::Time & current_time,
  const double vehicle_max_longitudinal_offset, const bool is_driving_forward,
  std::vector<size_t> & collision_index, const double max_dist = std::numeric_limits<double>::max(),
  const double max_prediction_time_for_collision_check = std::numeric_limits<double>::max());

std::vector<AC_ROS::geometry_msgs::msg::PointStamped> willCollideWithSurroundObstacle(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj,
  const std::vector<Polygon2d> & traj_polygons, const AC_ROS::std_msgs::msg::Header & obj_header,
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath & predicted_path,
  const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape, const AC_ROS::builtin_interfaces::msg::Time & current_time,
  const double max_dist, const double ego_obstacle_overlap_time_threshold,
  const double max_prediction_time_for_collision_check, std::vector<size_t> & collision_index,
  const double vehicle_max_longitudinal_offset, const bool is_driving_forward);

std::vector<Polygon2d> createOneStepPolygons(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj,
  const vehicle_info_util::VehicleInfo & vehicle_info, const double expand_width);

AC_ROS::geometry_msgs::msg::PointStamped calcNearestCollisionPoint(
  const size_t & first_within_idx,
  const std::vector<AC_ROS::geometry_msgs::msg::PointStamped> & collision_points,
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & decimated_traj,
  const double vehicle_max_longitudinal_offset, const bool is_driving_forward);

}  // namespace polygon_utils

}  // namespace planning
}  // namespace wch_design

#endif  // OBSTACLE_VELOCITY_LIMITER__POLYGON_UTILS_H_