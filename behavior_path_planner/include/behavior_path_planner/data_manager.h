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

#ifndef BEHAVIOR_PATH_PLANNER__DATA_MANAGER_HPP_
#define BEHAVIOR_PATH_PLANNER__DATA_MANAGER_HPP_

#include "behavior_path_planner/parameters.h"
#include <route_handler/route_handler.h>

#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"
#include "builtin_interfaces.h"

#include <lanelet2_core/geometry/Lanelet.h>
#include "time_utils/time_utils.h"

#include <memory>
#include <string>

using namespace migration_utils;

namespace behavior_path_planner
{
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::geometry_msgs::msg::AccelWithCovarianceStamped;
using AC_ROS::geometry_msgs::msg::PoseStamped;
using AC_ROS::nav_msgs::msg::OccupancyGrid;
using AC_ROS::nav_msgs::msg::Odometry;
using route_handler::RouteHandler;
using AC_ROS::builtin_interfaces::msg::Time;
using AC_ROS::builtin_interfaces::msg::Duration;
struct BoolStamped
{
  explicit BoolStamped(bool in_data) : data(in_data) {}
  bool data{false};
  Time stamp = migration_utils::getTimeStampNow();
};

struct ModuleNameStamped
{
  std::string module_name = "NONE";
  Time stamp = migration_utils::getTimeStampNow();
};

struct Approval
{
  BoolStamped is_approved{false};
  ModuleNameStamped is_force_approved{};
};

struct DrivableLanes
{
  lanelet::ConstLanelet right_lane;
  lanelet::ConstLanelet left_lane;
  lanelet::ConstLanelets middle_lanes;
};

struct PlannerData
{
  PoseStamped* self_pose{};
  Odometry* self_odometry{};
  AccelWithCovarianceStamped* self_acceleration{};
  PredictedObjects* dynamic_object{};
  OccupancyGrid* occupancy_grid{};
  std::shared_ptr<PathWithLaneId> reference_path{std::make_shared<PathWithLaneId>()};
  std::shared_ptr<PathWithLaneId> prev_output_path{std::make_shared<PathWithLaneId>()};
  lanelet::ConstLanelets current_lanes{};
  std::shared_ptr<RouteHandler> route_handler{std::make_shared<RouteHandler>()};
  BehaviorPathPlannerParameters parameters{};
  Approval approval{};
  double init_offset{};
  double current_lat_err{0.0};
  double left_max_width{};
  double right_max_width{};
};

}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__DATA_MANAGER_HPP_
