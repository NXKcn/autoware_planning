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

#ifndef SCENE_MODULE__CROSSWALK__MANAGER_HPP_
#define SCENE_MODULE__CROSSWALK__MANAGER_HPP_

#include <scene_module/crosswalk/scene_crosswalk.h>
#include <scene_module/crosswalk/scene_walkway.h>
#include <scene_module/scene_module_interface.h>

#include <autoware_auto_planning_msgs.h>
#include <tier4_api_msgs.h>

#include <functional>
#include <memory>
#include <set>
#include <vector>

namespace behavior_velocity_planner
{
class CrosswalkModuleManager : public SceneModuleManagerInterfaceWithRTC
{
public:
  explicit CrosswalkModuleManager(exec::Runnable& r, int domain_id = 0);

  const char * getModuleName() override { return "crosswalk"; }

private:
  CrosswalkModule::PlannerParam crosswalk_planner_param_{};

  void launchNewModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

  std::function<bool(const std::shared_ptr<SceneModuleInterface> &)> getModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;
  bool iscomfortstopgetModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

private:
  // 参数变量 - 改为普通类型变量并设置默认值
  double external_input_timeout_ = 1.0;
};

class WalkwayModuleManager : public SceneModuleManagerInterface
{
public:
  explicit WalkwayModuleManager(exec::Runnable& r, int domain_id = 0);

  const char * getModuleName() override { return "walkway"; }

private:
  WalkwayModule::PlannerParam walkway_planner_param_{};

  void launchNewModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

  std::function<bool(const std::shared_ptr<SceneModuleInterface> &)> getModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;
  bool iscomfortstopgetModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

private:
  // 参数变量 - 改为普通类型变量并设置默认值
  double external_input_timeout_ = 1.0;
};
}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__CROSSWALK__MANAGER_HPP_
