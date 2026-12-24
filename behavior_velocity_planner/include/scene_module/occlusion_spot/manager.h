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

#ifndef SCENE_MODULE__OCCLUSION_SPOT__MANAGER_HPP_
#define SCENE_MODULE__OCCLUSION_SPOT__MANAGER_HPP_

#include <scene_module/occlusion_spot/occlusion_spot_utils.h>
#include <scene_module/occlusion_spot/scene_occlusion_spot.h>
#include <scene_module/scene_module_interface.h>

#include <autoware_auto_perception_msgs.h>
#include <autoware_auto_planning_msgs.h>
#include <geometry_msgs.h>
#include <nav_msgs.h>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <memory>
#include <set>
#include <string>
#include <vector>

namespace behavior_velocity_planner
{
class OcclusionSpotModuleManager : public SceneModuleManagerInterface
{
public:
  explicit OcclusionSpotModuleManager(exec::Runnable& r, int domain_id = 0);

  const char * getModuleName() override { return "occlusion_spot"; }

private:
  enum class ModuleID { OCCUPANCY, OBJECT };
  using PlannerParam = occlusion_spot_utils::PlannerParam;

  PlannerParam planner_param_;
  int64_t module_id_;

  void launchNewModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

  std::function<bool(const std::shared_ptr<SceneModuleInterface> &)> getModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;
  bool iscomfortstopgetModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

private:
  // 参数变量 - 改为普通类型变量并设置默认值
  double detection_area_offset_ = 30.0;
  double dist_thr_ = 10.0;
  double angle_thr_ = M_PI / 5.0;
};
}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__OCCLUSION_SPOT__MANAGER_HPP_
