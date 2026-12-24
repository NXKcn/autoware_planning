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

#include <scene_module/blind_spot/manager.h>
#include <utilization/boost_geometry_helper.h>
#include <utilization/util.h>

#include <lanelet2_core/primitives/BasicRegulatoryElements.h>

#include <memory>
#include <set>
#include <string>
#include <vector>
#include <iostream>

namespace behavior_velocity_planner
{
BlindSpotModuleManager::BlindSpotModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterfaceWithRTC(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());
  // planner_param_.use_pass_judge_line = node.declare_parameter(ns + ".use_pass_judge_line", false);
  // planner_param_.stop_line_margin = node.declare_parameter(ns + ".stop_line_margin", 1.0);
  // planner_param_.backward_length = node.declare_parameter(ns + ".backward_length", 15.0);
  // planner_param_.ignore_width_from_center_line =
  //   node.declare_parameter(ns + ".ignore_width_from_center_line", 1.0);
  // planner_param_.max_future_movement_time =
  //   node.declare_parameter(ns + ".max_future_movement_time", 10.0);
  
  // 获取参数值
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "blind_spot_use_pass_judge_line"});
  planner_param_.use_pass_judge_line = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "blind_spot_stop_line_margin"});
  planner_param_.stop_line_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "blind_spot_backward_length"});
  planner_param_.backward_length = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "blind_spot_ignore_width_from_center_line"});
  planner_param_.ignore_width_from_center_line = csValue;
  std::cout << "blind_spot_ignore_width_from_center_line: " << planner_param_.ignore_width_from_center_line << std::endl;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "blind_spot_max_future_movement_time"});
  planner_param_.max_future_movement_time = csValue;
}

void BlindSpotModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  for (const auto & ll : planning_utils::getLaneletsOnPath(
         path, planner_data_->route_handler_->getLaneletMapPtr(),
         planner_data_->current_pose.pose)) {
    const auto lane_id = ll.id();
    const auto module_id = lane_id;

    if (isModuleRegistered(module_id)) {
      continue;
    }

    // Is turning lane?
    const std::string turn_direction = ll.attributeOr("turn_direction", "else");
    if (turn_direction != "left" && turn_direction != "right") {
      continue;
    }

    registerModule(std::make_shared<BlindSpotModule>(
      module_id, lane_id, planner_data_, planner_param_
      ));
    generateUUID(module_id);
    updateRTCStatus(
      getUUID(module_id), true, std::numeric_limits<double>::lowest(), path.header.stamp);
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
BlindSpotModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto lane_id_set = planning_utils::getLaneIdSetOnPath(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);

  return [lane_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return lane_id_set.count(scene_module->getModuleId()) == 0;
  };
}
bool BlindSpotModuleManager::iscomfortstopgetModuleExpiredFunction(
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
