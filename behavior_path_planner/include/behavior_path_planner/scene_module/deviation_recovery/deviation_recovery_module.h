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
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef BEHAVIOR_PATH_PLANNER_SCENE_MODULE_DEVIATION_RECOVERY_PATH_HPP_
#define BEHAVIOR_PATH_PLANNER_SCENE_MODULE_DEVIATION_RECOVERY_PATH_HPP_

#include <vector>
#include "behavior_path_planner/scene_module/scene_module_interface.h"

#include "autoware_auto_planning_msgs.h"

using namespace acfw::rte;
using namespace migration_utils;
using namespace planning;

namespace behavior_path_planner
{
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using Pose = AC_ROS::geometry_msgs::msg::Pose;

struct DeviationRecoveryParameters
{
  double finish_judge_buffer;
  double deviation_threshold;
  double drivable_area_left_bound_offset;
  double drivable_area_right_bound_offset;
};

class SceneInterface_DeviationRecoveryModule : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class DeviationRecoveryModule : public SceneModuleInterface
{
public:
  DeviationRecoveryModule(exec::Runnable& r,
    const std::string & name,
    const DeviationRecoveryParameters & parameters, int domain_id = 0);

  bool isExecutionRequested() const override;
  bool isExecutionReady() const override;
  BT::NodeStatus updateState() override;
  BehaviorModuleOutput plan() override;
  BehaviorModuleOutput run() override;
  CandidateOutput planCandidate() const override;
  void onEntry() override;
  void onExit() override;

  void setParameters(const DeviationRecoveryParameters & parameters);
  bool hasFinished() const;

  void acceptVisitor(
    [[maybe_unused]] const std::shared_ptr<SceneModuleVisitor> & visitor) const override
  {
  }

private:
  DeviationRecoveryParameters parameters_;
  module_utils::SceneInterface* pub_debug_marker_ = nullptr;
  PathWithLaneId getReferencePath() const;
  void generateShiftPath();
  void initParam();
  PathWithLaneId generateSplineByCurrentPose(
    const AC_ROS::geometry_msgs::msg::Pose & current_pose, PathWithLaneId & reference_path);

  PathWithLaneId shift_path_{};
  Pose end_pose_;
};

}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER_SCENE_MODULE_PULL_OUT_PULL_OUT_PATH_HPP_
