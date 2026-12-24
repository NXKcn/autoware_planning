// Copyright 2020 Tier IV, Inc.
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

#ifndef UTILIZATION__DEBUG_HPP_
#define UTILIZATION__DEBUG_HPP_

#include <utilization/util.h>

#include <visualization_msgs/msg/marker_array.h>

#include <string>
#include <vector>

using AC_ROS::builtin_interfaces::msg::Time;

namespace behavior_velocity_planner
{
namespace debug
{
AC_ROS::visualization_msgs::msg::MarkerArray createPolygonMarkerArray(
  const AC_ROS::geometry_msgs::msg::Polygon & polygon, const std::string & ns, const int64_t module_id,
  const Time & now, const double x, const double y, const double z, const double r,
  const double g, const double b);
AC_ROS::visualization_msgs::msg::MarkerArray createPathMarkerArray(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path, const std::string & ns,
  const int64_t lane_id, const Time & now, const double x, const double y, const double z,
  const double r, const double g, const double b);
AC_ROS::visualization_msgs::msg::MarkerArray createObjectsMarkerArray(
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects & objects, const std::string & ns,
  const int64_t module_id, const Time & now, const double r, const double g,
  const double b);
AC_ROS::visualization_msgs::msg::MarkerArray createPointsMarkerArray(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & points, const std::string & ns,
  const int64_t module_id, const Time & now, const double x, const double y, const double z,
  const double r, const double g, const double b);
}  // namespace debug
}  // namespace behavior_velocity_planner
#endif  // UTILIZATION__DEBUG_HPP_
