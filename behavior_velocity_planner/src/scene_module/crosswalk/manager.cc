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

#include <scene_module/crosswalk/manager.h>
#include <utilization/util.h>

#include <memory>
#include <set>
#include <string>
#include <vector>
#include <iostream>

namespace
{
std::vector<lanelet::ConstLanelet> getCrosswalksOnPath(
  const AC_ROS::geometry_msgs::msg::Pose & current_pose,
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
  const lanelet::LaneletMapPtr lanelet_map,
  const std::shared_ptr<const lanelet::routing::RoutingGraphContainer> & overall_graphs)
{
  std::vector<lanelet::ConstLanelet> crosswalks;

  // Add current lane id
  const auto nearest_lane_id =
    behavior_velocity_planner::planning_utils::getNearestLaneId(path, lanelet_map, current_pose);

  std::vector<int64_t> unique_lane_ids;
  if (nearest_lane_id) {
    // Add subsequent lane_ids from nearest lane_id
    unique_lane_ids = behavior_velocity_planner::planning_utils::getSubsequentLaneIdsSetOnPath(
      path, *nearest_lane_id);
  } else {
    // Add all lane_ids in path
    unique_lane_ids = behavior_velocity_planner::planning_utils::getSortedLaneIdsFromPath(path);
  }

  for (const auto lane_id : unique_lane_ids) {
    const auto ll = lanelet_map->laneletLayer.get(lane_id);

    constexpr int PEDESTRIAN_GRAPH_ID = 1;
    const auto conflicting_crosswalks = overall_graphs->conflictingInGraph(ll, PEDESTRIAN_GRAPH_ID);
    for (const auto & crosswalk : conflicting_crosswalks) {
      crosswalks.push_back(crosswalk);
    }
  }

  return crosswalks;
}

std::set<int64_t> getCrosswalkIdSetOnPath(
  const AC_ROS::geometry_msgs::msg::Pose & current_pose,
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
  const lanelet::LaneletMapPtr lanelet_map,
  const std::shared_ptr<const lanelet::routing::RoutingGraphContainer> & overall_graphs)
{
  std::set<int64_t> crosswalk_id_set;

  for (const auto & crosswalk :
       getCrosswalksOnPath(current_pose, path, lanelet_map, overall_graphs)) {
    crosswalk_id_set.insert(crosswalk.id());
  }

  return crosswalk_id_set;
}
}  // namespace

namespace behavior_velocity_planner
{
CrosswalkModuleManager::CrosswalkModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterfaceWithRTC(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());

  // for crosswalk parameters
  auto & cp = crosswalk_planner_param_;
  // cp.show_processing_time = node.declare_parameter(ns + ".show_processing_time", true);
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_show_processing_time"});
  cp.show_processing_time = csValue;

  // param for stop position
  // cp.stop_line_distance = node.declare_parameter(ns + ".stop_line_distance", 1.5);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stop_line_distance"});
  cp.stop_line_distance = csValue;
  // cp.stop_margin = node.declare_parameter(ns + ".stop_margin", 1.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stop_margin"});
  cp.stop_margin = csValue;
  // cp.stop_line_margin = node.declare_parameter(ns + ".stop_line_margin", 5.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stop_line_margin"});
  cp.stop_line_margin = csValue;
  // cp.stop_position_threshold = node.declare_parameter(ns + ".stop_position_threshold", 1.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stop_position_threshold"});
  cp.stop_position_threshold = csValue;

  // param for ego velocity
  // cp.min_slow_down_velocity = node.declare_parameter(ns + ".min_slow_down_velocity", 5.0 / 3.6);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_min_slow_down_velocity"});
  double tmp                = csValue;
  cp.min_slow_down_velocity = static_cast<float>(tmp);
  // cp.max_slow_down_jerk = node.declare_parameter(ns + ".max_slow_down_jerk", -0.7);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_max_slow_down_jerk"});
  cp.max_slow_down_jerk = csValue;
  // cp.max_slow_down_accel = node.declare_parameter(ns + ".max_slow_down_accel", -2.5);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_max_slow_down_accel"});
  cp.max_slow_down_accel = csValue;
  // cp.no_relax_velocity = node.declare_parameter(ns + ".no_relax_velocity", 2.78);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_no_relax_velocity"});
  cp.no_relax_velocity = csValue;

  // param for stuck vehicle
  // cp.stuck_vehicle_velocity = node.declare_parameter(ns + ".stuck_vehicle_velocity", 1.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stuck_vehicle_velocity"});
  cp.stuck_vehicle_velocity = csValue;
  // cp.max_lateral_offset = node.declare_parameter(ns + ".max_lateral_offset", 2.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_max_lateral_offset"});
  cp.max_lateral_offset = csValue;
  // cp.stuck_vehicle_attention_range =
  //   node.declare_parameter(ns + ".stuck_vehicle_attention_range", 10.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stuck_vehicle_attention_range"});
  cp.stuck_vehicle_attention_range = csValue;

  // param for pass judge logic
  // cp.ego_pass_first_margin = node.declare_parameter(ns + ".ego_pass_first_margin", 6.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_ego_pass_first_margin"});
  cp.ego_pass_first_margin = csValue;
  // cp.ego_pass_later_margin = node.declare_parameter(ns + ".ego_pass_later_margin", 10.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_ego_pass_later_margin"});
  cp.ego_pass_later_margin = csValue;
  // cp.stop_object_velocity =
  //   node.declare_parameter(ns + ".stop_object_velocity_threshold", 0.5 / 3.6);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_stop_object_velocity_threshold"});
  cp.stop_object_velocity = csValue;
  // cp.min_object_velocity = node.declare_parameter(ns + ".min_object_velocity", 5.0 / 3.6);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_min_object_velocity"});
  cp.min_object_velocity = csValue;
  // cp.max_yield_timeout = node.declare_parameter(ns + ".max_yield_timeout", 3.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_max_yield_timeout"});
  cp.max_yield_timeout = csValue;
  // cp.ego_yield_query_stop_duration =
  //   node.declare_parameter(ns + ".ego_yield_query_stop_duration", 0.1);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_ego_yield_query_stop_duration"});
  cp.ego_yield_query_stop_duration = csValue;
  // param for input data
  // Parameter not in config, using default value
  // cp.external_input_timeout = node.declare_parameter(ns + ".external_input_timeout", 1.0);
  cp.external_input_timeout = external_input_timeout_;
  // cp.tl_state_timeout = node.declare_parameter(ns + ".tl_state_timeout", 1.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_tl_state_timeout"});
  cp.tl_state_timeout = csValue;

  // param for target area & object
  // cp.crosswalk_attention_range = node.declare_parameter(ns + ".crosswalk_attention_range", 10.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_crosswalk_attention_range"});
  cp.crosswalk_attention_range = csValue;
  std::cout << "crosswalk_attention_range: " << cp.crosswalk_attention_range << std::endl;
  // cp.look_unknown = node.declare_parameter(ns + ".target_object.unknown", true);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_target_object_unknown"});
  cp.look_unknown = csValue;
  // cp.look_bicycle = node.declare_parameter(ns + ".target_object.bicycle", true);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_target_object_bicycle"});
  cp.look_bicycle = csValue;
  // cp.look_motorcycle = node.declare_parameter(ns + ".target_object.motorcycle", true);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_target_object_motorcycle"});
  cp.look_motorcycle = csValue;
  // cp.look_pedestrian = node.declare_parameter(ns + ".target_object.pedestrian", true);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "crosswalk_target_object_pedestrian"});
  cp.look_pedestrian = csValue;
}

void CrosswalkModuleManager::launchNewModules(const PathWithLaneId & path)
{
  const auto rh = planner_data_->route_handler_;
  for (const auto & crosswalk : getCrosswalksOnPath(
         planner_data_->current_pose.pose, path, rh->getLaneletMapPtr(),
         rh->getOverallGraphPtr())) {
    const auto module_id = crosswalk.id();
    if (!isModuleRegistered(module_id)) {
      registerModule(std::make_shared<CrosswalkModule>(
        module_id, crosswalk, crosswalk_planner_param_));
      generateUUID(module_id);
      updateRTCStatus(
        getUUID(module_id), true, std::numeric_limits<double>::lowest(), path.header.stamp);
    }
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
CrosswalkModuleManager::getModuleExpiredFunction(const PathWithLaneId & path)
{
  const auto rh = planner_data_->route_handler_;
  const auto crosswalk_id_set = getCrosswalkIdSetOnPath(
    planner_data_->current_pose.pose, path, rh->getLaneletMapPtr(), rh->getOverallGraphPtr());

  return [crosswalk_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return crosswalk_id_set.count(scene_module->getModuleId()) == 0;
  };
}

bool CrosswalkModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto rh = planner_data_->route_handler_;
  const auto crosswalk_id_set = getCrosswalkIdSetOnPath(
    planner_data_->current_pose.pose, path, rh->getLaneletMapPtr(), rh->getOverallGraphPtr());

  if(crosswalk_id_set.empty()) {
    return true;
  }
  else{
    return false;
  }
}

WalkwayModuleManager::WalkwayModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterface(r,getModuleName(), domain_id)
{
  const std::string ns(getModuleName());

  // for walkway parameters
  auto & wp = walkway_planner_param_;
  // wp.stop_line_distance = node.declare_parameter(ns + ".stop_line_distance", 1.0);
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "walkway_stop_line_distance"});
  wp.stop_line_distance = csValue;
  // wp.stop_duration_sec = node.declare_parameter(ns + ".stop_duration_sec", 1.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "walkway_stop_duration_sec"});
  wp.stop_duration_sec = csValue;
  // Parameter not in config, using default value
  // wp.external_input_timeout = node.declare_parameter(ns + ".external_input_timeout", 1.0);
  wp.external_input_timeout = external_input_timeout_;
}

void WalkwayModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto rh = planner_data_->route_handler_;
  for (const auto & crosswalk : getCrosswalksOnPath(
         planner_data_->current_pose.pose, path, rh->getLaneletMapPtr(),
         rh->getOverallGraphPtr())) {
    const auto module_id = crosswalk.id();
    if (
      !isModuleRegistered(module_id) &&
      crosswalk.attributeOr(lanelet::AttributeNamesString::Subtype, std::string("")) ==
        lanelet::AttributeValueString::Walkway) {
      registerModule(std::make_shared<WalkwayModule>(
        module_id, crosswalk, walkway_planner_param_));
    }
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
WalkwayModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto rh = planner_data_->route_handler_;
  const auto walkway_id_set = getCrosswalkIdSetOnPath(
    planner_data_->current_pose.pose, path, rh->getLaneletMapPtr(), rh->getOverallGraphPtr());

  return [walkway_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return walkway_id_set.count(scene_module->getModuleId()) == 0;
  };
}

bool WalkwayModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto rh = planner_data_->route_handler_;
  const auto walkway_id_set = getCrosswalkIdSetOnPath(
    planner_data_->current_pose.pose, path, rh->getLaneletMapPtr(), rh->getOverallGraphPtr());

  if(walkway_id_set.empty()) {
    return true;
  }
  else{
    return false;
  }
}
}  // namespace behavior_velocity_planner
