// Copyright 2023 TIER IV, Inc.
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

#ifndef AUTOWARE__PATH_SMOOTHER__TYPE_ALIAS_HPP_
#define AUTOWARE__PATH_SMOOTHER__TYPE_ALIAS_HPP_

#include "autoware_internal_debug_msgs.h"
#include "autoware_planning_msgs.h"
#include "geometry_msgs.h"
#include "nav_msgs.h"
#include "std_msgs.h"

#define PathSmoother "planning__autoware_path_smoother"

namespace autoware::path_smoother
{
// std_msgs
using AC_ROS::std_msgs::msg::Header;
// planning
using AC_ROS::autoware_planning_msgs::msg::Path;
using AC_ROS::autoware_planning_msgs::msg::PathPoint;
using AC_ROS::autoware_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_planning_msgs::msg::TrajectoryPoint;
// navigation
using AC_ROS::nav_msgs::msg::Odometry;
// debug
using AC_ROS::autoware_internal_debug_msgs::msg::Float64Stamped;
using AC_ROS::autoware_internal_debug_msgs::msg::StringStamped;
}  // namespace autoware::path_smoother

#endif  // AUTOWARE__PATH_SMOOTHER__TYPE_ALIAS_HPP_
