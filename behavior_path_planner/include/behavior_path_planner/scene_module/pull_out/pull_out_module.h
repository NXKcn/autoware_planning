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

#ifndef BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OUT__PULL_OUT_MODULE_HPP_
#define BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OUT__PULL_OUT_MODULE_HPP_

#include "behavior_path_planner/scene_module/pull_out/geometric_pull_out.h"
#include "behavior_path_planner/scene_module/pull_out/pull_out_parameters.h"
#include "behavior_path_planner/scene_module/pull_out/pull_out_path.h"
#include "behavior_path_planner/scene_module/pull_out/shift_pull_out.h"
#include "behavior_path_planner/scene_module/scene_module_interface.h"
#include "behavior_path_planner/scene_module/utils/geometric_parallel_parking.h"
#include "behavior_path_planner/scene_module/utils/path_shifter.h"

#include <lane_departure_checker/lane_departure_checker.h>
#include <lanelet2_extension/utility/message_conversion.h>
#include <lanelet2_extension/utility/utilities.h>
#include <vehicle_info_util/vehicle_info.h>
#include <vehicle_info_util/vehicle_info_util.h>

#include "autoware_auto_planning_msgs.h"

#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace transform_frame_ac;

namespace behavior_path_planner
{
using AC_ROS::geometry_msgs::msg::PoseArray;
using lane_departure_checker::LaneDepartureChecker;
using AC_ROS::builtin_interfaces::msg::Time;
using AC_ROS::builtin_interfaces::msg::Duration;

struct PullOutStatus
{
  PullOutPath pull_out_path;
  size_t current_path_idx = 0;
  PlannerType planner_type = PlannerType::NONE;
  PathWithLaneId backward_path;
  lanelet::ConstLanelets current_lanes;
  lanelet::ConstLanelets pull_out_lanes;
  std::vector<DrivableLanes> lanes;
  std::vector<uint64_t> lane_follow_lane_ids;
  std::vector<uint64_t> pull_out_lane_ids;
  bool is_safe = false;
  bool back_finished = false;
  Pose pull_out_start_pose;
};

class RTCInterface_PullOutModule : public rtc_interface::RTCInterface
{
  public:
    using rtc_interface::RTCInterface::RTCInterface;
};

class SceneInterface_PullOutModule : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class SteeringFactorInterface_PullOutModule : public SteeringFactorInterface
{
  public:
    using SteeringFactorInterface::SteeringFactorInterface;
};

class PullOutModule : public SceneModuleInterface
{
public:
  PullOutModule(exec::Runnable& r,
    const std::string & name,
    const PullOutParameters & parameters, int domain_id = 0);

  BehaviorModuleOutput run() override;

  bool isExecutionRequested() const override;
  bool isExecutionReady() const override;
  BT::NodeStatus updateState() override;
  BehaviorModuleOutput plan() override;
  BehaviorModuleOutput planWaitingApproval() override;
  CandidateOutput planCandidate() const override;
  void onEntry() override;
  void onExit() override;
  bool isCurrentPoseOnMiddleOfTheRoad() const;
  
  void setParameters(const PullOutParameters & parameters) { parameters_ = parameters; }
  void resetStatus();

  void acceptVisitor(
    [[maybe_unused]] const std::shared_ptr<SceneModuleVisitor> & visitor) const override
  {
  }

  void publishRTCStatus() override
  {
    if (!rtc_interface_ptr_) {
      return;
    }
    rtc_interface_ptr_->publishCooperateStatus(migration_utils::getTimeStampNow());
  }

  bool isActivated() override
  {
    if (!rtc_interface_ptr_) {
      return true;
    }
    if (rtc_interface_ptr_->isRegistered(uuid_)) {
      return rtc_interface_ptr_->isActivated(uuid_);
    }
    return false;
  }

  void publishSteeringFactor() override
  {
    if (!steering_factor_interface_ptr_) {
      return;
    }
    steering_factor_interface_ptr_->publishSteeringFactor(migration_utils::getTimeStampNow());
  }

  void publishDebugMarker() override { pub_debug_marker_->publishMarkerArray(&debug_marker_); }

  void lockRTCCommand() override
  {
    if (!rtc_interface_ptr_) {
      return;
    }
    rtc_interface_ptr_->lockCommandUpdate();
  }

  void unlockRTCCommand() override
  {
    if (!rtc_interface_ptr_) {
      return;
    }
    rtc_interface_ptr_->unlockCommandUpdate();
  }

  void updateRTCStatus(const double start_distance, const double finish_distance)
  {
    if (!rtc_interface_ptr_) {
      return;
    }
    rtc_interface_ptr_->updateCooperateStatus(
      uuid_, isExecutionReady(), start_distance, finish_distance, migration_utils::getTimeStampNow());
  }

  void removeRTCStatus() override
  {
    if (!rtc_interface_ptr_) {
      return;
    }
    rtc_interface_ptr_->clearCooperateStatus();
  }

  mutable MarkerArray debug_marker_;
  module_utils::SceneInterface* pub_debug_marker_ = nullptr;
  planning::rtc_interface::RTCInterface* rtc_interface_ptr_ = nullptr;
  SteeringFactorInterface* steering_factor_interface_ptr_ = nullptr;
  
private:
  PullOutParameters parameters_;
  vehicle_info_util::VehicleInfo vehicle_info_;

  std::vector<std::shared_ptr<PullOutPlannerBase>> pull_out_planners_;
  PullOutStatus status_;

  std::deque<AC_ROS::nav_msgs::msg::Odometry*> odometry_buffer_;

  std::unique_ptr<Time> last_route_received_time_;
  std::unique_ptr<Time> last_pull_out_start_update_time_;
  std::unique_ptr<Pose> last_approved_pose_;

  std::shared_ptr<PullOutPlannerBase> getCurrentPlanner() const;
  PathWithLaneId getFullPath() const;
  ParallelParkingParameters getGeometricPullOutParameters() const;
  std::vector<Pose> searchBackedPoses();

  std::shared_ptr<LaneDepartureChecker> lane_departure_checker_;

  // turn signal
  TurnSignalInfo calcTurnSignalInfo() const;

  void incrementPathIndex();
  PathWithLaneId getCurrentPath() const;
  void planWithPriorityOnEfficientPath(
    const std::vector<Pose> & start_pose_candidates, const Pose & goal_pose);
  void planWithPriorityOnShortBackDistance(
    const std::vector<Pose> & start_pose_candidates, const Pose & goal_pose);
  void updatePullOutStatus();
  static bool isOverlappedWithLane(
    const lanelet::ConstLanelet & candidate_lanelet,
    const tier4_autoware_utils::LinearRing2d & vehicle_footprint);
  bool hasFinishedPullOut() const;
  void checkBackFinished();
  bool isStopped();
  bool hasFinishedCurrentPath();

  void setDebugData() const;
};
}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OUT__PULL_OUT_MODULE_HPP_
