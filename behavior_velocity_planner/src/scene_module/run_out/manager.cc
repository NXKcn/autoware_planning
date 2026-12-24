// Copyright 2022 TIER IV, Inc.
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

#include "scene_module/run_out/manager.h"
#include <iostream>

namespace behavior_velocity_planner
{
namespace
{
}  // namespace

RunOutModuleManager::RunOutModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterface(r, getModuleName(), domain_id)
{
  // Vehicle Parameters
  {
    const auto vehicle_info = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
    auto & p = planner_param_.vehicle_param;
    p.base_to_front = vehicle_info.wheel_base_m + vehicle_info.front_overhang_m;
    p.base_to_rear = vehicle_info.rear_overhang_m;
    p.width = vehicle_info.vehicle_width_m;
    p.wheel_tread = vehicle_info.wheel_tread_m;
    p.right_overhang = vehicle_info.right_overhang_m;
    p.left_overhang = vehicle_info.left_overhang_m;
  }
  const std::string ns(getModuleName());

  {
    auto & p = planner_param_.smoother;
    // smoother parameters are already declared in behavior velocity node, so use get parameter
    // p.start_jerk = node.get_parameter("backward.start_jerk").get_value<double>();
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE_COMMON, "backward_start_jerk"});
    p.start_jerk = csValue;
    std::cout << "backward_start_jerk_: " << p.start_jerk << std::endl;
  }

  {
    auto & p = planner_param_.common;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE_COMMON, "normal_min_jerk"});
    p.normal_min_jerk = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE_COMMON, "normal_min_acc"});
    p.normal_min_acc = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE_COMMON, "limit_min_jerk"});
    p.limit_min_jerk = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE_COMMON, "limit_min_acc"});
    p.limit_min_acc = csValue;
  }

  {
    auto & p = planner_param_.run_out;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_detection_method"});
    p.detection_method = static_cast<acfw::cs::client::String>(csValue);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_use_partition_lanelet"});
    p.use_partition_lanelet = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_specify_decel_jerk"});
    p.specify_decel_jerk = csValue;
    std::cout << "specify_decel_jerk_: " << p.specify_decel_jerk << std::endl;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_stop_margin"});
    p.stop_margin = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_passing_margin"});
    p.passing_margin = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_deceleration_jerk"});
    p.deceleration_jerk = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_detection_distance"});
    double tmp = csValue;
    p.detection_distance = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_detection_span"});
    tmp = csValue;
    p.detection_span = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_min_vel_ego_kmph"});
    tmp = csValue;
    p.min_vel_ego_kmph = static_cast<float>(tmp);
  }

  {
    auto & p = planner_param_.detection_area;
    const std::string ns_da = ns + ".detection_area";
    acfw::cs::client::CSValue     csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_detection_area_margin_ahead"});
    double tmp = csValue;
    p.margin_ahead = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_detection_area_margin_behind"});
    tmp = csValue;
    p.margin_behind = static_cast<float>(tmp);
  }

  {
    auto & p = planner_param_.dynamic_obstacle;
    const std::string ns_do = ns + ".dynamic_obstacle";
    acfw::cs::client::CSValue     csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_min_vel_kmph"});
    double tmp = csValue;
    p.min_vel_kmph = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_max_vel_kmph"});
    tmp = csValue;
    p.max_vel_kmph = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_diameter"});
    tmp = csValue;
    p.diameter = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_height"});
    tmp = csValue;
    p.height = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_max_prediction_time"});
    tmp = csValue;
    p.max_prediction_time = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_time_step"});
    tmp = csValue;
    p.time_step = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_dynamic_obstacle_points_interval"});
    tmp = csValue;
    p.points_interval = static_cast<float>(tmp);
  }

  {
    auto & p = planner_param_.approaching;
    const std::string ns_a = ns + ".approaching";
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_approaching_enable"});
    p.enable = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_approaching_margin"});
    double tmp = csValue;
    p.margin = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_approaching_limit_vel_kmph"});
    tmp = csValue;
    p.limit_vel_kmph = static_cast<float>(tmp);
  }

  {
    auto & p = planner_param_.state_param;
    const std::string ns_s = ns + ".state";
    acfw::cs::client::CSValue     csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_state_stop_thresh"});
    double tmp = csValue;
    p.stop_thresh = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_state_stop_time_thresh"});
    tmp = csValue;
    p.stop_time_thresh = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_state_disable_approach_dist"});
    tmp = csValue;
    p.disable_approach_dist = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_state_keep_approach_duration"});
    tmp = csValue;
    p.keep_approach_duration = static_cast<float>(tmp);
  }

  {
    auto & p = planner_param_.slow_down_limit;
    const std::string ns_m = ns + ".slow_down_limit";
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_slow_down_limit_enable"});
    p.enable = csValue;
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_slow_down_limit_max_jerk"});
    double tmp = csValue;
    p.max_jerk = static_cast<float>(tmp);
    
    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "run_out_slow_down_limit_max_acc"});
    tmp = csValue;
    p.max_acc = static_cast<float>(tmp);
  }

  debug_ptr_ = std::make_shared<RunOutDebug>(r);
  setDynamicObstacleCreator(r);
}

void RunOutModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  if (path.points.empty()) {
    return;
  }

  constexpr int64_t module_id = 0;
  if (!isModuleRegistered(module_id)) {
    registerModule(std::make_shared<RunOutModule>(
      module_id, planner_data_, planner_param_, 
      std::move(dynamic_obstacle_creator_), debug_ptr_));
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
RunOutModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  return
    [&path]([[maybe_unused]] const std::shared_ptr<SceneModuleInterface> & scene_module) -> bool {
      return false;
    };
}

bool RunOutModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  if(path.points.empty()) {
    return true;
  }
  else{
    return false;
  }
}

void RunOutModuleManager::setDynamicObstacleCreator(exec::Runnable& r)
{
  using run_out_utils::DetectionMethod;

  const auto detection_method_enum = run_out_utils::toEnum(planner_param_.run_out.detection_method);
  switch (detection_method_enum) {
    case DetectionMethod::Object:
      dynamic_obstacle_creator_ = std::make_unique<DynamicObstacleCreatorForObject>();
      break;

    case DetectionMethod::ObjectWithoutPath:
      dynamic_obstacle_creator_ =
        std::make_unique<DynamicObstacleCreatorForObjectWithoutPath>();
      break;

    case DetectionMethod::Points:
      dynamic_obstacle_creator_ = std::make_unique<DynamicObstacleCreatorForPoints>(r);
      break;

    default:
      WarnLogStream("[run_out_module]: detection method is invalid. use default method (Object).");
      dynamic_obstacle_creator_ = std::make_unique<DynamicObstacleCreatorForObject>();
      break;
  }

  dynamic_obstacle_creator_->setParam(planner_param_.dynamic_obstacle);
}
}  // namespace behavior_velocity_planner
