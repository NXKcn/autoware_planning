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

#ifndef BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OVER__PULL_OVER_MODULE_HPP_
#define BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OVER__PULL_OVER_MODULE_HPP_

#include "behavior_path_planner/scene_module/pull_over/geometric_pull_over.h"
#include "behavior_path_planner/scene_module/pull_over/goal_searcher.h"
#include "behavior_path_planner/scene_module/pull_over/pull_over_parameters.h"
#include "behavior_path_planner/scene_module/pull_over/shift_pull_over.h"
#include "behavior_path_planner/scene_module/scene_module_interface.h"
#include "behavior_path_planner/scene_module/utils/geometric_parallel_parking.h"
#include "behavior_path_planner/scene_module/utils/occupancy_grid_based_collision_detector.h"

#include <lane_departure_checker/lane_departure_checker.h>
#include "autoware_auto_planning_msgs.h"
#include "autoware_auto_vehicle_msgs.h"

#include "module_utils/pull_over.h"

#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace behavior_path_planner
{
using AC_ROS::autoware_auto_vehicle_msgs::msg::HazardLightsCommand;
using AC_ROS::geometry_msgs::msg::PoseArray;
using lane_departure_checker::LaneDepartureChecker;
using AC_ROS::nav_msgs::msg::OccupancyGrid;
using AC_ROS::visualization_msgs::msg::Marker;
using AC_ROS::visualization_msgs::msg::MarkerArray;
using AC_ROS::builtin_interfaces::msg::Time; 

enum PathType {
  NONE = 0,
  SHIFT,
  ARC_FORWARD,
  ARC_BACKWARD,
};

struct PUllOverStatus
{
  std::shared_ptr<PullOverPlannerBase> planner{};
  PullOverPath pull_over_path{};
  size_t current_path_idx{0};
  std::shared_ptr<PathWithLaneId> prev_stop_path{nullptr};
  lanelet::ConstLanelets current_lanes{};
  lanelet::ConstLanelets pull_over_lanes{};
  std::vector<DrivableLanes> lanes{};  // current + pull_over
  bool has_decided_path{false};
  bool is_safe{false};
  bool prev_is_safe{false};
  bool has_decided_velocity{false};
  bool has_requested_approval{false};
};

class RTCInterface_PullOverModule : public rtc_interface::RTCInterface
{
  public:
    using rtc_interface::RTCInterface::RTCInterface;
};

class SceneInterface_PullOverModule : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class SteeringFactorInterface_PullOverModule : public SteeringFactorInterface
{
  public:
    using SteeringFactorInterface::SteeringFactorInterface;
};

class PullOverModule : public SceneModuleInterface
{
public:
  PullOverModule(exec::Runnable& r,
    const std::string & name,
    const PullOverParameters & parameters,
    int domain_id = 0);

  BehaviorModuleOutput run() override;

  bool isExecutionRequested() const override;
  bool isExecutionReady() const override;
  BT::NodeStatus updateState() override;
  void onTimer();
  bool planWithEfficientPath();
  bool planWithCloseGoal();
  BehaviorModuleOutput plan() override;
  BehaviorModuleOutput planWaitingApproval() override;
  CandidateOutput planCandidate() const override;
  void onEntry() override;
  void onExit() override;

  void setParameters(const PullOverParameters & parameters);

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
  PullOverParameters parameters_;

  std::vector<std::shared_ptr<PullOverPlannerBase>> pull_over_planners_;
  std::shared_ptr<GoalSearcherBase> goal_searcher_;

  module_utils::PullOver* goal_pose_pub_ = nullptr;

  PullOverPath shift_parking_path_;
  vehicle_info_util::VehicleInfo vehicle_info_;

  const double pull_over_lane_length_{200.0};
  const double check_distance_{100.0};

  PUllOverStatus status_;
  std::shared_ptr<OccupancyGridBasedCollisionDetector> occupancy_grid_map_;
  Pose modified_goal_pose_;
  Pose refined_goal_pose_;
  std::vector<GoalCandidate> goal_candidates_;
  GeometricParallelParking parallel_parking_planner_;
  ParallelParkingParameters parallel_parking_parameters_;
  std::deque<AC_ROS::nav_msgs::msg::Odometry*> odometry_buffer_;
  tier4_autoware_utils::LinearRing2d vehicle_footprint_;
  std::unique_ptr<Time> last_received_time_;
  std::unique_ptr<Time> last_approved_time_;
  std::unique_ptr<Pose> last_approved_pose_;

  void incrementPathIndex();
  PathWithLaneId getCurrentPath() const;
  PathWithLaneId getFullPath() const;
  PathWithLaneId getReferencePath() const;
  PathWithLaneId generateStopPath() const;
  Pose calcRefinedGoal() const;
  ParallelParkingParameters getGeometricPullOverParameters() const;
  bool isLongEnoughToParkingStart(
    const PathWithLaneId & path, const Pose & parking_start_pose) const;
  bool isLongEnough(
    const lanelet::ConstLanelets & lanelets, const Pose & goal_pose, const double buffer = 0) const;
  double calcMinimumShiftPathDistance() const;
  std::pair<double, double> calcDistanceToPathChange() const;

  bool isStopped();
  bool hasFinishedCurrentPath();
  bool hasFinishedPullOver();
  void updateOccupancyGrid();
  void resetStatus();

  TurnSignalInfo calcTurnSignalInfo() const;

  // debug
  void setDebugData();
  void printParkingPositionError() const;
};
}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__SCENE_MODULE__PULL_OVER__PULL_OVER_MODULE_HPP_
