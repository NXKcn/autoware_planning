// Copyright 2020 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <scene_module/speed_bump/manager.h>

// #include <autoware/behavior_velocity_planner_common/utilization/util.hpp>
// #include <autoware_lanelet2_extension/regulatory_elements/speed_bump.hpp>
// #include <autoware_lanelet2_extension/utility/query.hpp>
#include <lanelet2_extension/regulatory_elements/speed_bump.h>
#include <lanelet2_extension/utility/query.h>
// #include <autoware_utils/ros/parameter.hpp>

// #include <tf2/utils.h>
#include "transform_frame_ac/tf2/utils.h"

#include <utilization/boost_geometry_helper.h>
#include <utilization/util.h>

#include <lanelet2_core/primitives/BasicRegulatoryElements.h>

#include <memory>
#include <set>
#include <string>
#include <vector>

#include <unordered_map>
#include <utility>
#include <iostream>
using namespace transform_frame_ac;
namespace behavior_velocity_planner
{
SpeedBumpModuleManager::SpeedBumpModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterfaceWithRTC(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());

  // planner_param_.slow_start_margin = node.declare_parameter(ns + ".slow_start_margin",1.0);
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_bump_slow_start_margin"});
  planner_param_.slow_start_margin = csValue;
  // planner_param_.slow_end_margin = node.declare_parameter(ns + ".slow_end_margin",1.0);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_bump_slow_end_margin"});
  planner_param_.slow_end_margin = csValue;
  // planner_param_.print_debug_info = node.declare_parameter(ns + ".print_debug_info", false);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_bump_print_debug_info"});
  planner_param_.print_debug_info = csValue;

  // limits for speed bump height and slow down speed
  // ns += ".speed_calculation";
  // planner_param_.speed_calculation_min_height =
  //   static_cast<float>(node.declare_parameter(ns + ".speed_calculation.min_height",0.05));
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_calculation_min_height"});
  double tmp                = csValue;
  planner_param_.speed_calculation_min_height = static_cast<float>(tmp);
  // planner_param_.speed_calculation_max_height =
  //   static_cast<float>(node.declare_parameter(ns + ".speed_calculation.max_height", 0.30));
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_calculation_max_height"});
  tmp = csValue;
  planner_param_.speed_calculation_max_height = static_cast<float>(tmp);
  // planner_param_.speed_calculation_min_speed =
  //   static_cast<float>(node.declare_parameter(ns + ".speed_calculation.min_speed", 1.39));
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_calculation_min_speed"});
  tmp = csValue;
  planner_param_.speed_calculation_min_speed = static_cast<float>(tmp);
  // planner_param_.speed_calculation_max_speed =
  //   static_cast<float>(node.declare_parameter(ns + ".speed_calculation.max_speed", 2.78));
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "speed_calculation_max_speed"});
  tmp = csValue;
  planner_param_.speed_calculation_max_speed = static_cast<float>(tmp);
  std::cout << "speed_calculation_max_speed: " << planner_param_.speed_calculation_max_speed <<"\n";
}

void SpeedBumpModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  // std::cout << "3333333333333333ego_velocity_rate is:" <<"\n";
  // for (const auto & 11: planning_utils::getLaneletsOnPath(
  // path, planner_data_->route_handler_->getLaneletMapPtr(),
  // planner_data_->current_pose.pose)) {
  // const auto lane_id = 11.id();
  // std::cout << "3333333333333333lane_id is:" << lane_id <<"\n";
  // const auto module_id = lane_id;
  // if (isModuleRegistered(module_id)) {
  // continue;
  // }
  // Is turning lane?
  // const std::string turn_direction = 11.attributeor("turn_direction", "else");
  // if (turn_direction != "left" && turn_direction != "right") {
  // continue;
  // }
  // registerModule(std::make_shared<BlindSpotModule>(
  // module_id, lane_id, planner_data_, planner_param_, logger_.get_child("blind_spot_module"),
  // clock_));
  for (const auto & speed_bump_with_lane_id: planning_utils::getRegElemMapOnPath<lanelet::autoware::SpeedBump>(
    path, planner_data_->route_handler_->getLaneletMapPtr(),
    // planner_data_->current_odometry->pose)) {
    planner_data_->current_pose.pose)) {
    const auto lane_id = speed_bump_with_lane_id.second.id();
    const auto module_id = speed_bump_with_lane_id.first->id();
    if (!isModuleRegistered (module_id)) {
      registerModule(std::make_shared<SpeedBumpModule>(
        module_id, lane_id, *speed_bump_with_lane_id.first, planner_param_
        ));
    }
    generateUUID(module_id);
    updateRTCStatus(
      getUUID (module_id), true, std::numeric_limits<double>:: lowest(), path.header.stamp);
  }
}

  // std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
  // SpeedBumpModuleManager::getModuleExpiredFunction(
  // const autoware_planning_msgs::msg::PathWithLaneId & path)
  // {
  // const auto speed_bump_id_set = planning_utils::getRegElemIdSetOnPath<lanelet::autoware::format_v2::SpeedBump>(
  // path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_odometry->pose);
  // return [speed_bump_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
  // return speed_bump_id_set.count(scene_module->getModuleId()) == 0;
  // };
  // }

  std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
SpeedBumpModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  speed_bump_id_set = planning_utils::getRegElemIdSetOnPath<lanelet::autoware::SpeedBump>(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  return [this] (const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return speed_bump_id_set.count(scene_module->getModuleId()) == 0;
  };
}

bool SpeedBumpModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  if(path.points.empty()) {
    return true;
  }
  else{
    return false;
  }
}

} // namespace behavior_velocity_planner

// #include <pluginlib/class_list_macros.hpp>
// PLUGINLIB_EXPORT_CLASS(
// autoware::behavior_velocity_planner::SpeedBumpModulePlugin,
// autoware::behavior_velocity_planner::PluginInterface)