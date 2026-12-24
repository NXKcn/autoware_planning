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

#include <lanelet2_extension/utility/utilities.h>
#include <scene_module/intersection/manager.h>
#include <utilization/boost_geometry_helper.h>
#include <utilization/util.h>

#include <lanelet2_core/primitives/BasicRegulatoryElements.h>

#include <memory>
#include <set>
#include <string>
#include <vector>

namespace behavior_velocity_planner
{
IntersectionModuleManager::IntersectionModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterfaceWithRTC(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());
  
  auto & ip = intersection_param_;
  const auto vehicle_info = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
  
  // 获取参数值
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_state_transit_margin_time"});
  ip.state_transit_margin_time = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_stop_line_margin"});
  ip.stop_line_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_keep_detection_line_margin"});
  ip.keep_detection_line_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_keep_detection_vel_thr"});
  ip.keep_detection_vel_thr = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_stuck_vehicle_detect_dist"});
  ip.stuck_vehicle_detect_dist = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_stuck_vehicle_ignore_dist"});
  double tmp                   = csValue;
  ip.stuck_vehicle_ignore_dist = tmp + vehicle_info.max_longitudinal_offset_m;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_stuck_vehicle_vel_thr"});
  ip.stuck_vehicle_vel_thr = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_intersection_velocity"});
  ip.intersection_velocity = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_intersection_max_accel"});
  ip.intersection_max_acc = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_detection_area_margin"});
  ip.detection_area_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_detection_area_right_margin"});
  ip.detection_area_right_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_detection_area_left_margin"});
  ip.detection_area_left_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_detection_area_length"});
  ip.detection_area_length = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_detection_area_angle_threshold"});
  ip.detection_area_angle_thr = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_min_predicted_path_confidence"});
  ip.min_predicted_path_confidence = csValue;
  
  // Parameter not in config, using default value
  ip.external_input_timeout = external_input_timeout_;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_collision_start_margin_time"});
  ip.collision_start_margin_time = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_collision_end_margin_time"});
  ip.collision_end_margin_time = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_use_stuck_stopline"});
  ip.use_stuck_stopline = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_assumed_front_car_decel"});
  ip.assumed_front_car_decel = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "intersection_enable_front_car_decel_prediction"});
  ip.enable_front_car_decel_prediction = csValue;
}

MergeFromPrivateModuleManager::MergeFromPrivateModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterface(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());
  
  auto & mp = merge_from_private_area_param_;
  
  // 获取参数值
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "merge_from_private_road_stop_duration_sec"});
  mp.stop_duration_sec = csValue;
  
  mp.detection_area_length = detection_area_length_;
  
  mp.detection_area_right_margin = detection_area_right_margin_;
  
  mp.detection_area_left_margin = detection_area_left_margin_;
  
  mp.stop_line_margin = stop_line_margin_;
}

void IntersectionModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)  
{
  const auto lanelets = planning_utils::getLaneletsOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  for (size_t i = 0; i < lanelets.size(); i++) {
    const auto ll = lanelets.at(i);
    const auto lane_id = ll.id();
    const auto module_id = lane_id;

    if (isModuleRegistered(module_id)) {
      continue;
    }

    // Is intersection?
    const std::string turn_direction = ll.attributeOr("turn_direction", "else");
    const auto is_intersection =
      turn_direction == "right" || turn_direction == "left" || turn_direction == "straight";
    if (!is_intersection) {
      continue;
    }
    registerModule(std::make_shared<IntersectionModule>(
      module_id, lane_id, planner_data_, intersection_param_));
    generateUUID(module_id);
    updateRTCStatus(
      getUUID(module_id), true, std::numeric_limits<double>::lowest(), path.header.stamp);
  }
}

void MergeFromPrivateModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto lanelets = planning_utils::getLaneletsOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  for (size_t i = 0; i < lanelets.size(); i++) {
    const auto ll = lanelets.at(i);
    const auto lane_id = ll.id();
    const auto module_id = lane_id;

    if (isModuleRegistered(module_id)) {
      continue;
    }

    // Is intersection?
    const std::string turn_direction = ll.attributeOr("turn_direction", "else");
    const auto is_intersection =
      turn_direction == "right" || turn_direction == "left" || turn_direction == "straight";
    if (!is_intersection) {
      continue;
    }

    // Is merging from private road?
    // In case the goal is in private road, check if this lanelet is conflicting with urban lanelet
    const std::string lane_location = ll.attributeOr("location", "else");
    if (lane_location == "private") {
      if (i + 1 < lanelets.size()) {
        const auto next_lane = lanelets.at(i + 1);
        const std::string next_lane_location = next_lane.attributeOr("location", "else");
        if (next_lane_location != "private") {
          registerModule(std::make_shared<MergeFromPrivateRoadModule>(
            module_id, lane_id, planner_data_, merge_from_private_area_param_));
          continue;
        }
      } else {
        const auto routing_graph_ptr = planner_data_->route_handler_->getRoutingGraphPtr();
        const auto conflicting_lanelets =
          lanelet::utils::getConflictingLanelets(routing_graph_ptr, ll);
        for (auto && conflicting_lanelet : conflicting_lanelets) {
          const std::string conflicting_attr = conflicting_lanelet.attributeOr("location", "else");
          if (conflicting_attr == "urban") {
            registerModule(std::make_shared<MergeFromPrivateRoadModule>(
              module_id, lane_id, planner_data_, merge_from_private_area_param_));
            continue;
          }
        }
      }
    }
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
IntersectionModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto lane_id_set = planning_utils::getLaneIdSetOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);

  return [lane_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return lane_id_set.count(scene_module->getModuleId()) == 0;
  };
}
bool IntersectionModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto lane_id_set = planning_utils::getLaneIdSetOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  if(lane_id_set.empty()) {
    return true;
  }
  else{
    return false;
  }
}
std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
MergeFromPrivateModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto lane_id_set = planning_utils::getLaneIdSetOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);

  return [lane_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return lane_id_set.count(scene_module->getModuleId()) == 0;
  };
}
bool MergeFromPrivateModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto lane_id_set = planning_utils::getLaneIdSetOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  if(lane_id_set.empty()) {
    return true;
  }
  else{
    return false;
  }
}
}  // namespace behavior_velocity_planner
