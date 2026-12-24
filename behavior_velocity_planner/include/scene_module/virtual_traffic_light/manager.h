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

#ifndef SCENE_MODULE__VIRTUAL_TRAFFIC_LIGHT__MANAGER_HPP_
#define SCENE_MODULE__VIRTUAL_TRAFFIC_LIGHT__MANAGER_HPP_

#include <scene_module/scene_module_interface.h>
#include <scene_module/virtual_traffic_light/scene.h>

#include <autoware_auto_planning_msgs.h>

#include <functional>
#include <memory>

namespace behavior_velocity_planner
{
class VirtualTrafficLightModuleManager : public SceneModuleManagerInterface
{
public:
  explicit VirtualTrafficLightModuleManager(exec::Runnable& r, int domain_id = 0);

  const char * getModuleName() override { return "virtual_traffic_light"; }

private:
  VirtualTrafficLightModule::PlannerParam planner_param_;
  void launchNewModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

  std::function<bool(const std::shared_ptr<SceneModuleInterface> &)> getModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;
  bool iscomfortstopgetModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

private:
  // 参数变量 - 改为普通类型变量并设置默认值
  double hold_stop_margin_distance_ = 0.0;
};
}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__VIRTUAL_TRAFFIC_LIGHT__MANAGER_HPP_
