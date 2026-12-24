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

#ifndef UTILIZATION__PATH_UTILIZATION_HPP_
#define UTILIZATION__PATH_UTILIZATION_HPP_

#include <tier4_autoware_utils/geometry/geometry.h>
#include <autoware_auto_planning_msgs.h>

#include <vector>

namespace behavior_velocity_planner
{
bool splineInterpolate(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & input, const double interval,
  AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & output);
AC_ROS::autoware_auto_planning_msgs::msg::Path interpolatePath(
  const AC_ROS::autoware_auto_planning_msgs::msg::Path & path, const double length,
  const double interval = 1.0);
AC_ROS::autoware_auto_planning_msgs::msg::Path filterLitterPathPoint(
  const AC_ROS::autoware_auto_planning_msgs::msg::Path & path);
AC_ROS::autoware_auto_planning_msgs::msg::Path filterStopPathPoint(
  const AC_ROS::autoware_auto_planning_msgs::msg::Path & path);
}  // namespace behavior_velocity_planner

#endif  // UTILIZATION__PATH_UTILIZATION_HPP_
