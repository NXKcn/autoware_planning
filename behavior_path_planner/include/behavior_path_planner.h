// Copyright 2025 AutoCore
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

#pragma once
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#include "behavior_path_plannerBase.h"

#include "behavior_path_planner/behavior_tree_manager.h"
#include "behavior_path_planner/data_manager.h"
#include "behavior_path_planner/scene_module/avoidance/avoidance_module.h"
#include "behavior_path_planner/scene_module/avoidance/avoidance_module_data.h"
#include "behavior_path_planner/scene_module/lane_change/lane_change_module.h"
#include "behavior_path_planner/scene_module/lane_following/lane_following_module.h"
#include "behavior_path_planner/scene_module/pull_out/pull_out_module.h"
#include "behavior_path_planner/scene_module/pull_over/pull_over_module.h"
#include "behavior_path_planner/scene_module/side_shift/side_shift_module.h"
#include "behavior_path_planner/scene_module/deviation_recovery/deviation_recovery_module.h"
#include "behavior_path_planner/steering_factor_interface.h"
#include "behavior_path_planner/turn_signal_decider.h"

#include "behavior_path_planner/utilities.h"
#include "behavior_path_planner/path_utilities.h"

#include <tier4_autoware_utils/ros/self_pose_listener.h>

#include "autoware_auto_mapping_msgs.h"
#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "autoware_auto_vehicle_msgs.h"
#include "autoware_planning_msgs.h"
#include "autoware_internal_planning_msgs.h"
#include "nav_msgs.h"
#include "tier4_planning_msgs.h"

#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include <tier4_autoware_utils/geometry/geometry.h>
#include "std_msgs.h"
#include "tier4_debug_msgs.h"

#include "autoware_utils/math/normalization.h"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <iostream>

using namespace acfw::rte;
using namespace behavior_path_planner;
using namespace behavior_path_planner::util;
using namespace migration_utils;

namespace planning
{
namespace behavior_path_planner_
{
#define PARAM "planning__behavior_path_planner"

using ApprovalMsg = AC_ROS::tier4_planning_msgs::msg::Approval;
using AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_planning_msgs::msg::Path;
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::autoware_auto_vehicle_msgs::msg::HazardLightsCommand;
using AC_ROS::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand;
using AC_ROS::autoware_planning_msgs::msg::LaneletRoute;
using AC_ROS::geometry_msgs::msg::TwistStamped;
using AC_ROS::geometry_msgs::msg::PoseStamped;
using AC_ROS::nav_msgs::msg::OccupancyGrid;
using AC_ROS::nav_msgs::msg::Odometry;
using AC_ROS::geometry_msgs::msg::AccelWithCovarianceStamped;
using steering_factor_interface::SteeringFactorInterface;
using AC_ROS::tier4_planning_msgs::msg::AvoidanceDebugMsgArray;
using AC_ROS::tier4_planning_msgs::msg::LaneChangeDebugMsgArray;
using AC_ROS::tier4_planning_msgs::msg::PathChangeModule;
using AC_ROS::tier4_planning_msgs::msg::Scenario;
using AC_ROS::visualization_msgs::msg::MarkerArray;

using tier4_autoware_utils::LinearRing2d;
using tier4_autoware_utils::Point2d;
using AC_ROS::tier4_debug_msgs::msg::Float32Stamped;

class SceneInterface_DrivableArea : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class SceneInterface_Bound : public module_utils::SceneInterface
{
  public:
    using module_utils::SceneInterface::SceneInterface;
};

class Behavior_path_planner : public Behavior_path_plannerBase
{
public:
    using Behavior_path_plannerBase::Behavior_path_plannerBase;

    ~Behavior_path_planner() noexcept;

    bool init() noexcept override;
    bool initTimer(const int &period_ms, const int &delay);

private:
    services::Timer timer_;

    std::shared_ptr<PlannerData> planner_data_;
    std::shared_ptr<BehaviorTreeManager> bt_manager_;
    SteeringFactorInterface* steering_factor_interface_ptr_;
    PoseStamped* self_pose_listener_{};
    Scenario* current_scenario_{nullptr};

    TurnSignalDecider turn_signal_decider_;
    module_utils::SceneInterface* pub_drivable_area_marker_ = nullptr;
    module_utils::SceneInterface* pub_bound_marker_ = nullptr;

    std::mutex mutex_pd_;  // mutex for planner_data_
    std::mutex mutex_bt_;  // mutex for bt_manager_

    // setup
    bool isDataReady();

    // parameters
    std::shared_ptr<AvoidanceParameters> avoidance_param_ptr;
    std::shared_ptr<LaneChangeParameters> lane_change_param_ptr;

    BehaviorPathPlannerParameters getCommonParam();
    BehaviorTreeManagerParam getBehaviorTreeManagerParam();
    SideShiftParameters getSideShiftParam();
    AvoidanceParameters getAvoidanceParam();
    LaneFollowingParameters getLaneFollowingParam();
    LaneChangeParameters getLaneChangeParam();
    PullOverParameters getPullOverParam();
    PullOutParameters getPullOutParam();
    DeviationRecoveryParameters getDeviationRecoveryParam();

    // callback
    void onVelocity(const Odometry* msg);
    void onAcceleration(const AccelWithCovarianceStamped* msg);
    void onUniformCompaction(const AC_ROS::std_msgs::msg::Float64* msg);
    void onPerception(const PredictedObjects* msg);
    void onOccupancyGrid(const OccupancyGrid* msg);
    void onPoseStamped(const PoseStamped* msg);
    void onExternalApproval(const ApprovalMsg* msg);
    void onForceApproval(const PathChangeModule* msg);
    void onMap(const HADMapBin* map_msg);
    void onRoute(const LaneletRoute* route_msg);
    void onCurrentLatErr(const Float32Stamped* msg);
    bool onSetParam();

    void publishAvoidancedebugmsgarray(const std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::AvoidanceDebugMsgArray> event);
    void publishHazardlightscommand(const AC_ROS::autoware_auto_vehicle_msgs::msg::HazardLightsCommand* event);
    void publishLanechangedebugmsgarray(const std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::LaneChangeDebugMsgArray> event);
    void publishPath(const AC_ROS::autoware_auto_planning_msgs::msg::Path* event);
    void publishPathwithlaneid(const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId> event);
    void publishTurnindicatorscommand(const AC_ROS::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand* event);

    PathWithLaneId modifyPathForSmoothGoalConnection(
        const PathWithLaneId & path) const;  // (TODO) move to util
    
    void run(const core::ContextInfo& context, services::Timer::CycleId cycle);

    std::shared_ptr<PathWithLaneId> getPath(
        const BehaviorModuleOutput & bt_out, const std::shared_ptr<PlannerData> planner_data);

    std::shared_ptr<PathWithLaneId> getPathCandidate(
        const BehaviorModuleOutput & bt_out, const std::shared_ptr<PlannerData> planner_data);

    bool skipSmoothGoalConnection(
        const std::vector<std::shared_ptr<SceneModuleStatus>> & statuses) const;

    bool isForcedCandidatePath() const;

    void publish_steering_factor(const TurnIndicatorsCommand & turn_signal);

    void publishSceneModuleDebugMsg();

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
    
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_BEHAVIOR_PATH_PLANNER()
};
}
}
