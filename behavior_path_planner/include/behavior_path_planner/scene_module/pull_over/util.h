// Copyright 2021 Tier IV, Inc.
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

#ifndef BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OVER__UTIL_HPP_
#define BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OVER__UTIL_HPP_

#include "behavior_path_planner/scene_module/pull_over/pull_over_module.h"
#include "behavior_path_planner/utilities.h"

#include <lane_departure_checker/lane_departure_checker.h>

#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"

#include <lanelet2_core/primitives/Primitive.h>
#include "time_utils/time_utils.h"

#include <memory>
#include <string>
#include <vector>

namespace behavior_path_planner
{
namespace pull_over_utils
{
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath;
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::geometry_msgs::msg::Twist;

// TODO(sugahara) move to util
PathWithLaneId combineReferencePath(const PathWithLaneId & path1, const PathWithLaneId & path2);
lanelet::ConstLanelets getPullOverLanes(const RouteHandler & route_handler);
PredictedObjects filterObjectsByLateralDistance(
  const Pose & ego_pose, const double vehicle_width, const PredictedObjects & objects,
  const double distance_thresh, const bool filter_inside);

// debug
Marker createPullOverAreaMarker(
  const Pose & start_pose, const Pose & end_pose, const int32_t id,
  const AC_ROS::std_msgs::msg::Header & header, const double base_link2front, const double base_link2rear,
  const double vehicle_width, const AC_ROS::std_msgs::msg::ColorRGBA & color);
MarkerArray createPosesMarkerArray(
  const std::vector<Pose> & poses, std::string && ns, const AC_ROS::std_msgs::msg::ColorRGBA & color);
MarkerArray createTextsMarkerArray(
  const std::vector<Pose> & poses, std::string && ns, const AC_ROS::std_msgs::msg::ColorRGBA & color);
MarkerArray createGoalCandidatesMarkerArray(
  std::vector<GoalCandidate> & goal_candidates, const AC_ROS::std_msgs::msg::ColorRGBA & color);
}  // namespace pull_over_utils
}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OVER__UTIL_HPP_
