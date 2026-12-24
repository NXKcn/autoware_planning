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

#ifndef BEHAVIOR_PATH_PLANNER__SCENE_MODULE__SCENE_MODULE_INTERFACE_HPP_
#define BEHAVIOR_PATH_PLANNER__SCENE_MODULE__SCENE_MODULE_INTERFACE_HPP_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/exec/Module.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "acfw/rte/comm/Cm.h"

#include "behavior_path_planner/data_manager.h"
#include "behavior_path_planner/scene_module/scene_module_visitor.h"
#include "behavior_path_planner/utilities.h"

#include <behavior_path_planner/steering_factor_interface.h>
#include <behavior_path_planner/turn_signal_decider.h>
#include <route_handler/route_handler.h>

#include "autoware_adapi_v1_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "autoware_auto_vehicle_msgs.h"
#include "tier4_planning_msgs.h"
#include "unique_identifier_msgs.h"
#include "visualization_msgs.h"

#include <behaviortree_cpp_v3/basic_types.h>

#include "time_utils/time_utils.h"
#include "RTCInterface.h"
#include "module_utils/scene_interface.h"

#include <algorithm>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>
#include <iostream>

using namespace acfw::rte;
using namespace migration_utils;
using namespace planning;

namespace behavior_path_planner
{
using AC_ROS::autoware_adapi_v1_msgs::msg::SteeringFactor;
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::autoware_auto_vehicle_msgs::msg::HazardLightsCommand;
using AC_ROS::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand;
using rtc_interface::RTCInterface;
using steering_factor_interface::SteeringFactorInterface;
using AC_ROS::tier4_planning_msgs::msg::AvoidanceDebugMsgArray;
using AC_ROS::unique_identifier_msgs::msg::UUID;
using AC_ROS::visualization_msgs::msg::MarkerArray;
using PlanResult = std::shared_ptr<PathWithLaneId>;


struct BehaviorModuleOutput
{
  BehaviorModuleOutput() = default;

  // path planed by module
  PlanResult path{};

  // path candidate planed by module
  PlanResult path_candidate{};

  TurnSignalInfo turn_signal_info{};
};

struct CandidateOutput
{
  CandidateOutput() = default;
  explicit CandidateOutput(const PathWithLaneId & path) : path_candidate{path} {}
  PathWithLaneId path_candidate{};
  double lateral_shift{0.0};
  double start_distance_to_path_change{std::numeric_limits<double>::lowest()};
  double finish_distance_to_path_change{std::numeric_limits<double>::lowest()};
};

class SceneModuleInterface
{
public:
  SceneModuleInterface(exec::Runnable& r,const std::string & name)
  : name_{name},
    uuid_(generateUUID()),
    is_waiting_approval_{false},
    current_state_{BT::NodeStatus::SUCCESS}
  {
    // std::cout << " SceneModuleInterface name:" << name << std::endl;
    // pub_debug_marker_ = r.startModule<module_utils::SceneInterface>(name);
  }

  virtual ~SceneModuleInterface() = default;

  /**
   * @brief Return SUCCESS if plan is not needed or plan is successfully finished,
   *        FAILURE if plan has failed, RUNNING if plan is on going.
   *        These condition is to be implemented in each modules.
   */
  virtual BT::NodeStatus updateState() = 0;

  /**
   * @brief Return true if the module has request for execution (not necessarily feasible)
   */
  virtual bool isExecutionRequested() const = 0;

  /**
   * @brief Return true if the execution is available (e.g. safety check for lane change)
   */
  virtual bool isExecutionReady() const = 0;

  /**
   * @brief Calculate path. This function is called with the plan is approved.
   */
  virtual BehaviorModuleOutput plan() = 0;

  /**
   * @brief Calculate path under waiting_approval condition.
   *        The default implementation is just to return the reference path.
   */
  virtual BehaviorModuleOutput planWaitingApproval()
  {
    BehaviorModuleOutput out;
    out.path = util::generateCenterLinePath(planner_data_);
    const auto candidate = planCandidate();
    out.path_candidate = std::make_shared<PathWithLaneId>(candidate.path_candidate);
    return out;
  }

  /**
   * @brief Get candidate path. This information is used for external judgement.
   */
  virtual CandidateOutput planCandidate() const = 0;

  /**
   * @brief update data for planning. Note that the call of this function does not mean
   *        that the module executed. It should only updates the data necessary for
   *        planCandidate (e.g., resampling of path).
   */
  virtual void updateData() {}

  /**
   * @brief Execute module. Once this function is executed,
   *        it will continue to run as long as it is in the RUNNING state.
   */
  virtual BehaviorModuleOutput run()
  {
    current_state_ = BT::NodeStatus::RUNNING;

    updateData();
  
    if (!isWaitingApproval()) {
      return plan();
    }

    // module is waiting approval. Check it.
    if (isActivated()) {
      DebugLog("Was waiting approval, and now approved. Do plan().");
      
      return plan();
    } else {
      DebugLog("keep waiting approval... Do planCandidate().");
      return planWaitingApproval();
    }
  }

  /**
   * @brief Called on the first time when the module goes into RUNNING.
   */
  virtual void onEntry() = 0;

  /**
   * @brief Called when the module exit from RUNNING.
   */
  virtual void onExit() = 0;

  /**
   * @brief Publish status if the module is requested to run
   */
  virtual void publishRTCStatus(){}

  /**
   * @brief Return true if the activation command is received
   */
  virtual bool isActivated(){return true;}

  virtual void publishSteeringFactor(){}

  /**
   * @brief set planner data
   */
  void setData(const std::shared_ptr<const PlannerData> & data) { planner_data_ = data; }

  virtual void publishDebugMarker() {}

  std::string name() const { return name_; }

  std::shared_ptr<const PlannerData> planner_data_;

  bool isWaitingApproval() const { return is_waiting_approval_; }

  virtual void lockRTCCommand(){}

  virtual void unlockRTCCommand(){}
  virtual void acceptVisitor(const std::shared_ptr<SceneModuleVisitor> & visitor) const = 0;

private:
  std::string name_;
  
protected:
  UUID uuid_;
  bool is_waiting_approval_;

  virtual void removeRTCStatus(){}

  void waitApproval() { is_waiting_approval_ = true; }

  void clearWaitingApproval() { is_waiting_approval_ = false; }

  static UUID generateUUID()
  {
    // Generate random number
    UUID uuid;
    std::mt19937 gen(std::random_device{}());
    std::independent_bits_engine<std::mt19937, 8, uint8_t> bit_eng(gen);
    std::generate(std::begin(uuid.uuid), std::end(uuid.uuid), bit_eng);

    return uuid;
  }

  template <class T>
  size_t findEgoIndex(const std::vector<T> & points) const
  {
    const auto & p = planner_data_;
    return motion_utils::findFirstNearestIndexWithSoftConstraints(
      points, p->self_pose->pose, p->parameters.ego_nearest_dist_threshold,
      p->parameters.ego_nearest_yaw_threshold);
  }

  template <class T>
  size_t findEgoSegmentIndex(const std::vector<T> & points) const
  {
    const auto & p = planner_data_;
    return motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      points, p->self_pose->pose, p->parameters.ego_nearest_dist_threshold,
      p->parameters.ego_nearest_yaw_threshold);
  }

public:
  BT::NodeStatus current_state_;
};

}  // namespace behavior_path_planner

#endif  // BEHAVIOR_PATH_PLANNER__SCENE_MODULE__SCENE_MODULE_INTERFACE_HPP_
