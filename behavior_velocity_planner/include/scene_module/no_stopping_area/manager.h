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

#ifndef SCENE_MODULE__NO_STOPPING_AREA__MANAGER_HPP_
#define SCENE_MODULE__NO_STOPPING_AREA__MANAGER_HPP_

#include "scene_module/no_stopping_area/scene_no_stopping_area.h"
#include "scene_module/scene_module_interface.h"
#include "autoware_auto_planning_msgs.h"

#include <functional>
#include <memory>

namespace behavior_velocity_planner
{
class NoStoppingAreaModuleManager : public SceneModuleManagerInterfaceWithRTC
{
public:
  explicit NoStoppingAreaModuleManager(exec::Runnable& r, int domain_id = 0);

  const char * getModuleName() override { return "no_stopping_area"; }

private:
  NoStoppingAreaModule::PlannerParam planner_param_;

  void launchNewModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

  std::function<bool(const std::shared_ptr<SceneModuleInterface> &)> getModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;
  bool iscomfortstopgetModuleExpiredFunction(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override;

  boost::optional<LineString2d> getStopLineGeometry2d(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
    const lanelet::autoware::NoStoppingArea & no_stopping_area_reg_elem,
    const double stop_line_margin) const;
};
}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__NO_STOPPING_AREA__MANAGER_HPP_
