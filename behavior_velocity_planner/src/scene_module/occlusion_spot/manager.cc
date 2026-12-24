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

#include <scene_module/occlusion_spot/manager.h>
#include <scene_module/occlusion_spot/scene_occlusion_spot.h>
#include <utilization/util.h>

#include <lanelet2_core/primitives/BasicRegulatoryElements.h>

#include <memory>
#include <string>
#include <vector>
#include <iostream>
namespace behavior_velocity_planner
{
using occlusion_spot_utils::DETECTION_METHOD;
using occlusion_spot_utils::PASS_JUDGE;

OcclusionSpotModuleManager::OcclusionSpotModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterface(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());
  
  auto & pp = planner_param_;
  
  // for detection type
  {
    // const std::string method = node.declare_parameter(ns + ".detection_method", "occupancy_grid");
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_detection_method"});
    const std::string method = static_cast<acfw::cs::client::String>(csValue);
    if (method == "occupancy_grid") {  // module id 0
      std::cout << "occlusion_spot detection_method: occupancy_grid" << std::endl;
      pp.detection_method = DETECTION_METHOD::OCCUPANCY_GRID;
      module_id_ = DETECTION_METHOD::OCCUPANCY_GRID;
    } else if (method == "predicted_object") {  // module id 1
      std::cout << "occlusion_spot detection_method: predicted_object" << std::endl;
      pp.detection_method = DETECTION_METHOD::PREDICTED_OBJECT;
      module_id_ = DETECTION_METHOD::PREDICTED_OBJECT;
    } else {
      throw std::invalid_argument{
        "[behavior_velocity]: occlusion spot detection method has invalid argument"};
    }
  }
  // for passable judgement
  {
    // const std::string pass_judge = node.declare_parameter(ns + ".pass_judge", "current_velocity");
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_pass_judge"});
    const std::string pass_judge = static_cast<acfw::cs::client::String>(csValue);
    if (pass_judge == "current_velocity") {
      pp.pass_judge = PASS_JUDGE::CURRENT_VELOCITY;
    } else if (pass_judge == "smooth_velocity") {
      pp.pass_judge = PASS_JUDGE::SMOOTH_VELOCITY;
    } else {
      throw std::invalid_argument{
        "[behavior_velocity]: occlusion spot pass judge method has invalid argument"};
    }
  }
  
  // 获取参数值
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_use_object_info"});
  pp.use_object_info = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_use_moving_object_ray_cast"});
  pp.use_moving_object_ray_cast = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_use_partition_lanelet"});
  pp.use_partition_lanelet = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_pedestrian_vel"});
  pp.pedestrian_vel = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_pedestrian_radius"});
  pp.pedestrian_radius = csValue;

  // debug
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_debug_is_show_occlusion"});
  pp.is_show_occlusion = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_debug_is_show_cv_window"});
  pp.is_show_cv_window = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_debug_is_show_processing_time"});
  pp.is_show_processing_time = csValue;

  // threshold
  // Parameter not in config, using default value
  pp.detection_area_offset = detection_area_offset_;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_threshold_detection_area_length"});
  pp.detection_area_length = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_threshold_stuck_vehicle_vel"});
  pp.stuck_vehicle_vel = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_threshold_lateral_distance"});
  pp.lateral_distance_thr = csValue;
  
  // Parameter not in config, using default value
  pp.dist_thr = dist_thr_;
  
  // Parameter not in config, using default value
  pp.angle_thr = angle_thr_;

  // ego additional velocity config
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_safety_ratio"});
  pp.v.safety_ratio = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_safe_margin"});
  pp.v.safe_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_max_slow_down_jerk"});
  pp.v.max_slow_down_jerk = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_max_slow_down_accel"});
  pp.v.max_slow_down_accel = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_non_effective_jerk"});
  pp.v.non_effective_jerk = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_non_effective_acceleration"});
  pp.v.non_effective_accel = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_motion_min_allowed_velocity"});
  pp.v.min_allowed_velocity = csValue;

  // detection_area param
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_detection_area_min_occlusion_spot_size"});
  pp.detection_area.min_occlusion_spot_size = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_detection_area_min_longitudinal_offset"});
  pp.detection_area.min_longitudinal_offset = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_detection_area_max_lateral_distance"});
  pp.detection_area.max_lateral_distance = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_detection_area_slice_length"});
  pp.detection_area.slice_length = csValue;
  
  // occupancy grid param
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_grid_free_space_max"});
  pp.grid.free_space_max = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "occlusion_spot_grid_occupied_min"});
  pp.grid.occupied_min = csValue;

  const auto vehicle_info = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
  pp.baselink_to_front = vehicle_info.max_longitudinal_offset_m;
  pp.wheel_tread = vehicle_info.wheel_tread_m;
  pp.right_overhang = vehicle_info.right_overhang_m;
  pp.left_overhang = vehicle_info.left_overhang_m;
}

void OcclusionSpotModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  if (path.points.empty()) return;
  // general
  if (!isModuleRegistered(module_id_)) {
    registerModule(std::make_shared<OcclusionSpotModule>(
      module_id_, planner_data_, planner_param_));
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
OcclusionSpotModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  return [path]([[maybe_unused]] const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return false;
  };
}

bool OcclusionSpotModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  if(path.points.empty()) {
    return true;
  }
  else{
    return false;
  }
}
}  // namespace behavior_velocity_planner
