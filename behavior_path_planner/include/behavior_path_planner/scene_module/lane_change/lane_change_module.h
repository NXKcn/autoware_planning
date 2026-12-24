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

#ifndef BEHAVIOR_PATH_PLANNER__SCENE_MODULE__LANE_CHANGE__LANE_CHANGE_MODULE_HPP_
#define BEHAVIOR_PATH_PLANNER__SCENE_MODULE__LANE_CHANGE__LANE_CHANGE_MODULE_HPP_

#include "behavior_path_planner/scene_module/lane_change/debug.h"
#include "behavior_path_planner/scene_module/lane_change/lane_change_module_data.h"
#include "behavior_path_planner/scene_module/lane_change/lane_change_path.h"
#include "behavior_path_planner/scene_module/scene_module_interface.h"
#include "behavior_path_planner/turn_signal_decider.h"
// #include "lane_departure_checker/lane_departure_checker.h"

#include "tier4_planning_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"

#include "transform_frame_ac/tf2/utils.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace planning;

namespace behavior_path_planner
{
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::geometry_msgs::msg::Twist;
// using lane_departure_checker::LaneDepartureChecker;
using marker_utils::CollisionCheckDebug;
using AC_ROS::tier4_planning_msgs::msg::LaneChangeDebugMsg;
using AC_ROS::tier4_planning_msgs::msg::LaneChangeDebugMsgArray;

class RTCInterface_LaneChangeModule_Left : public rtc_interface::RTCInterface
{
  public:
    using rtc_interface::RTCInterface::RTCInterface;
};

class RTCInterface_LaneChangeModule_Right : public rtc_interface::RTCInterface
{
  public:
    using rtc_interface::RTCInterface::RTCInterface;
};

class SceneInterface_LaneChangeModule : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class SteeringFactorInterface_LaneChangeModule : public SteeringFactorInterface
{
  public:
    using SteeringFactorInterface::SteeringFactorInterface;
};

class LaneChangeModule : public SceneModuleInterface
{
public:
  LaneChangeModule(exec::Runnable& r,
    const std::string & name,
    std::shared_ptr<LaneChangeParameters> parameters, int domain_id = 0);

  BehaviorModuleOutput run() override;

  bool isExecutionRequested() const override;
  bool isExecutionReady() const override;
  BT::NodeStatus updateState() override;
  BehaviorModuleOutput plan() override;
  BehaviorModuleOutput planWaitingApproval() override;
  CandidateOutput planCandidate() const override;
  void onEntry() override;
  void onExit() override;

  std::shared_ptr<LaneChangeDebugMsgArray> get_debug_msg_array() const;
  void acceptVisitor(
    [[maybe_unused]] const std::shared_ptr<SceneModuleVisitor> & visitor) const override;

  void publishRTCStatus() override
  {
    rtc_interface_left_->publishCooperateStatus(migration_utils::getTimeStampNow());
    rtc_interface_right_->publishCooperateStatus(migration_utils::getTimeStampNow());
  }

  std::string to_string(const AC_ROS::unique_identifier_msgs::msg::UUID & uuid)
  {
    std::stringstream ss;
    for (auto i = 0; i < 16; ++i) {
      ss << std::hex << std::setfill('0') << std::setw(2) << +uuid.uuid[i];
    }
    return ss.str();
  }

  bool isActivated() override
  {
    if (rtc_interface_left_->isRegistered(uuid_left_)) {
      return rtc_interface_left_->isActivated(uuid_left_);
    }
    if (rtc_interface_right_->isRegistered(uuid_right_)) {
      return rtc_interface_right_->isActivated(uuid_right_);
    }
    return false;
  }

  void lockRTCCommand() override
  {
    rtc_interface_left_->lockCommandUpdate();
    rtc_interface_right_->lockCommandUpdate();
  }

  void unlockRTCCommand() override
  {
    rtc_interface_left_->unlockCommandUpdate();
    rtc_interface_right_->unlockCommandUpdate();
  }

  void publishSteeringFactor() override
  {
    if (!steering_factor_interface_ptr_) {
      return;
    }
    steering_factor_interface_ptr_->publishSteeringFactor(migration_utils::getTimeStampNow());
  }

  void publishDebugMarker() override { pub_debug_marker_->publishMarkerArray(&debug_marker_); }

  mutable MarkerArray debug_marker_;
  module_utils::SceneInterface* pub_debug_marker_ = nullptr;
  planning::rtc_interface::RTCInterface* rtc_interface_ptr_ = nullptr;
  SteeringFactorInterface* steering_factor_interface_ptr_ = nullptr;

private:
  // LaneChangeParameters parameters_;
  std::shared_ptr<LaneChangeParameters> parameters_;
  
  LaneChangeStatus status_;
  PathShifter path_shifter_;
  mutable LaneChangeDebugMsgArray lane_change_debug_msg_array_;
  // LaneDepartureChecker lane_departure_checker_;

  double lane_change_lane_length_{200.0};
  double check_distance_{100.0};

  planning::rtc_interface::RTCInterface* rtc_interface_left_ = nullptr;
  planning::rtc_interface::RTCInterface* rtc_interface_right_ = nullptr;
  UUID uuid_left_;
  UUID uuid_right_;

  bool is_activated_ = false;

  void waitApprovalLeft(const double start_distance, const double finish_distance)
  {
    rtc_interface_left_->updateCooperateStatus(
      uuid_left_, isExecutionReady(), start_distance, finish_distance, migration_utils::getTimeStampNow());
    is_waiting_approval_ = true;
  }

  void waitApprovalRight(const double start_distance, const double finish_distance)
  {
    rtc_interface_right_->updateCooperateStatus(
      uuid_right_, isExecutionReady(), start_distance, finish_distance, migration_utils::getTimeStampNow());
    is_waiting_approval_ = true;
  }

  void updateRTCStatus(const CandidateOutput & candidate)
  {
    if (candidate.lateral_shift > 0.0) {
      rtc_interface_left_->updateCooperateStatus(
        uuid_left_, isExecutionReady(), candidate.start_distance_to_path_change,
        candidate.finish_distance_to_path_change, migration_utils::getTimeStampNow());
      return;
    }
    if (candidate.lateral_shift < 0.0) {
      rtc_interface_right_->updateCooperateStatus(
        uuid_right_, isExecutionReady(), candidate.start_distance_to_path_change,
        candidate.finish_distance_to_path_change, migration_utils::getTimeStampNow());
      return;
    }

    WarnLogStream(
      "Direction is UNKNOWN, start_distance = " << candidate.start_distance_to_path_change);
  }

  void removeRTCStatus() override
  {
    rtc_interface_left_->clearCooperateStatus();
    rtc_interface_right_->clearCooperateStatus();
  }

  PathWithLaneId getReferencePath() const;
  lanelet::ConstLanelets getLaneChangeLanes(
    const lanelet::ConstLanelets & current_lanes, const double lane_change_lane_length) const;
  std::pair<bool, bool> getSafePath(
    const lanelet::ConstLanelets & lane_change_lanes, const double check_distance,
    LaneChangePath & safe_path) const;

  void updateLaneChangeStatus();
  void generateExtendedDrivableArea(PathWithLaneId & path);
  void updateOutputTurnSignal(BehaviorModuleOutput & output);
  void updateSteeringFactorPtr(const BehaviorModuleOutput & output);

  void updateSteeringFactorPtr(
    const CandidateOutput & output, const LaneChangePath & selected_path) const;
  bool isSafe() const;
  bool isValidPath(const PathWithLaneId & path) const;
  bool isNearEndOfLane() const;
  bool isCurrentSpeedLow() const;
  bool isAbortConditionSatisfied() const;
  bool hasFinishedLaneChange() const;
  void resetParameters();

  // getter
  Pose getEgoPose() const;
  Twist getEgoTwist() const;
  AC_ROS::std_msgs::msg::Header getRouteHeader() const;

  // debug
  mutable std::unordered_map<std::string, CollisionCheckDebug> object_debug_;
  mutable std::vector<LaneChangePath> debug_valid_path_;

  void setObjectDebugVisualization() const;
};
}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__SCENE_MODULE__LANE_CHANGE__LANE_CHANGE_MODULE_HPP_
