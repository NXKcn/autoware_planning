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

#include <scene_module/virtual_traffic_light/manager.h>
#include <tier4_autoware_utils/math/unit_conversion.h>

#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>

namespace behavior_velocity_planner
{
using lanelet::autoware::VirtualTrafficLight;

VirtualTrafficLightModuleManager::VirtualTrafficLightModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterface(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());

  {
    auto & p = planner_param_;
    
    // 获取参数值
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "virtual_traffic_light_max_delay_sec"});
    p.max_delay_sec = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "virtual_traffic_light_near_line_distance"});
    p.near_line_distance = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "virtual_traffic_light_dead_line_margin"});
    p.dead_line_margin = csValue;
    
    // Parameter not in config, using default value
    p.hold_stop_margin_distance = hold_stop_margin_distance_;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "virtual_traffic_light_max_yaw_deviation_deg"});
    p.max_yaw_deviation_rad = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "virtual_traffic_light_check_timeout_after_stop_line"});
    p.check_timeout_after_stop_line = csValue;
  }
}

void VirtualTrafficLightModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  for (const auto & m : planning_utils::getRegElemMapOnPath<VirtualTrafficLight>(
         path, planner_data_->route_handler_->getLaneletMapPtr(),
         planner_data_->current_pose.pose)) {
    // Use lanelet_id to unregister module when the route is changed
    const auto lane_id = m.second.id();
    const auto module_id = lane_id;
    if (!isModuleRegistered(module_id)) {
      registerModule(std::make_shared<VirtualTrafficLightModule>(
        module_id, lane_id, *m.first, m.second, planner_param_));
    }
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
VirtualTrafficLightModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto id_set = planning_utils::getLaneletIdSetOnPath<VirtualTrafficLight>(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);

  return [id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return id_set.count(scene_module->getModuleId()) == 0;
  };
}

bool VirtualTrafficLightModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto id_set = planning_utils::getLaneletIdSetOnPath<VirtualTrafficLight>(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  if(id_set.empty()) {
    return true;
  }
  else{
    return false;
  }
}

}  // namespace behavior_velocity_planner
