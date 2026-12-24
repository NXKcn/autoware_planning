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

#ifndef BEHAVIOR_PATH_PLANNER__SCENE_MODULE__SIDE_SHIFT__SIDE_SHIFT_MODULE_HPP_
#define BEHAVIOR_PATH_PLANNER__SCENE_MODULE__SIDE_SHIFT__SIDE_SHIFT_MODULE_HPP_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

#include "behavior_path_planner/scene_module/scene_module_interface.h"
#include "behavior_path_planner/scene_module/utils/path_shifter.h"

#include "autoware_auto_perception_msgs.h"
#include "tier4_planning_msgs.h"

#include "time_utils/time_utils.h"
#include "RTCInterface.h"
#include "module_utils/side_shift.h"

#include <memory>
#include <string>
#include <utility>

namespace behavior_path_planner
{
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::nav_msgs::msg::OccupancyGrid;
using AC_ROS::tier4_planning_msgs::msg::LateralOffset;

struct SideShiftParameters
{
  double time_to_start_shifting;
  double min_distance_to_start_shifting;
  double shifting_lateral_jerk;
  double min_shifting_distance;
  double min_shifting_speed;
  double drivable_area_resolution;
  double drivable_area_width;
  double drivable_area_height;
  double shift_request_time_limit;
  // drivable area expansion
  double drivable_area_right_bound_offset;
  double drivable_area_left_bound_offset;
};

class SceneInterface_SideShiftModule : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class SideShift_SideShiftModule : public module_utils::SideShift
{
  public:
    using module_utils::SideShift::SideShift;
};

class SideShiftModule : public SceneModuleInterface
{
public:
  SideShiftModule(exec::Runnable& r,const std::string & name,
    const SideShiftParameters & parameters, int domain_id = 0);

  bool isExecutionRequested() const override;
  bool isExecutionReady() const override;
  bool isReadyForNextRequest(
    const double & min_request_time_sec, bool override_requests = false) const noexcept;
  BT::NodeStatus updateState() override;
  void updateData() override;
  BehaviorModuleOutput plan() override;
  BehaviorModuleOutput planWaitingApproval() override;
  CandidateOutput planCandidate() const override;
  void onEntry() override;
  void onExit() override;

  void setParameters(const SideShiftParameters & parameters);

  void acceptVisitor(
    [[maybe_unused]] const std::shared_ptr<SceneModuleVisitor> & visitor) const override
  {
  }

  mutable MarkerArray debug_marker_;
  module_utils::SceneInterface* pub_debug_marker_ = nullptr;
private:
  services::Timer timer_;
  module_utils::SideShift* lateral_offset_subscriber_ = nullptr;
  void initVariables();

  void onLateralOffset(const core::ContextInfo& context, services::Timer::CycleId cycle);

  // non-const methods
  void adjustDrivableArea(ShiftedPath * path) const;

  ShiftLine calcShiftLine() const;

  bool addShiftLine();

  // const methods
  void publishPath(const PathWithLaneId & path) const;

  double getClosestShiftLength() const;

  // member
  PathWithLaneId refined_path_{};
  std::shared_ptr<PathWithLaneId> reference_path_{std::make_shared<PathWithLaneId>()};
  lanelet::ConstLanelets current_lanelets_;
  SideShiftParameters parameters_;

  // Current lateral offset to shift the reference path.
  double lateral_offset_{0.0};

  // Flag to check lateral offset change is requested
  bool lateral_offset_change_request_{false};

  // Triggered when offset is changed, released when start pose is refound.
  bool start_pose_reset_request_{false};

  PathShifter path_shifter_;

  ShiftedPath prev_output_;
  ShiftLine prev_shift_line_;

  // NOTE: this function is ported from avoidance.
  PoseStamped getUnshiftedEgoPose(const ShiftedPath & prev_path) const;
  inline PoseStamped getEgoPose() const { return *(planner_data_->self_pose); }
  PathWithLaneId calcCenterLinePath(
    const std::shared_ptr<const PlannerData> & planner_data, const PoseStamped & pose) const;

  mutable Time last_requested_shift_change_time_{migration_utils::getTimeStampNow()};
};

}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__SCENE_MODULE__SIDE_SHIFT__SIDE_SHIFT_MODULE_HPP_
