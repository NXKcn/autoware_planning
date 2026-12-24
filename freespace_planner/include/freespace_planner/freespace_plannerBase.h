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

// NOTICE !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// Do not change me, it will be automatically replaced by updating
// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

#pragma once

#include <chrono>
#include <memory>
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "autoware_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"
#include "autoware_auto_vehicle_msgs_ros2_event.h"
#include "autoware_auto_system_msgs_ros2_event.h"
#include "kq_msgs_ros2_event.h"
#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "acfw/rte/comm/Cm.h"
#include "operation_msgs_ros2_method.h"

using namespace acfw::rte;


#define SOA_CALLBACK_DECLARE_FOR_FREESPACE_PLANNER() \
    void onRouteSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onRouteSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event) override; \
    bool initRouteSub() override; \
    void onOccupancyGridSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOccupancyGridSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event) override; \
    bool initOccupancyGridSub() override; \
    void onScenarioSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onScenarioSubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event) override; \
    bool initScenarioSub() override; \
    void onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdomSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdomSub() override; \
    void onTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectoryPub() override; \
    void onDebugPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugPoseArrayPub() override; \
    void onParkingStatePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initParkingStatePub() override; \
    void onDebugPartialPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugPartialPoseArrayPub() override; \
    void onSubGoal1State(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubGoal1Event(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initSubGoal1() override; \
    void onSubGoal2State(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubGoal2Event(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initSubGoal2() override; \
    void onSubCuspPointState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubCuspPointEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initSubCuspPoint() override; \
    void onSubControlModeState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubControlModeEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport* event) override; \
    bool initSubControlMode() override; \
    void onSubAutowareStateState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubAutowareStateEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_system_msgs::msg::AutowareState* event) override; \
    bool initSubAutowareState() override; \
    void onSubIsInLaneState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubIsInLaneEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event) override; \
    bool initSubIsInLane() override; \
    void onSubPlanningStatusState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubPlanningStatusEvent(const core::ContextInfo& ctx, const ACRT::kq_msgs::msg::GoalReached* event) override; \
    bool initSubPlanningStatus() override; \
    void onSubControlDataState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubControlDataEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::UInt8* event) override; \
    bool initSubControlData() override; \
    void onSubLaneletMapState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubLaneletMapEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initSubLaneletMap() override; \
    void onEbTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initEbTrajectoryPub() override; \
    void onGoalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initGoalPub() override; \
    void onPlanningStatePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPlanningStatePub() override; \
    void onClientEngageState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodClientEngageReply(const core::ContextInfo& ctx, acfw::cm::Result result, const ACRT::operation_msgs::srv::EngageReturn* reply) override; \
    bool initClientEngage() override; \
    void onOriginTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initOriginTrajectoryPub() override; \
    void onSqpTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initSqpTrajectoryPub() override; \
    void onNewSqpTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initNewSqpTrajectoryPub() override; \
    void onDebugPartialEbPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugPartialEbPoseArrayPub() override; \
    void onDebugSqpPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugSqpPoseArrayPub() override; \
    void onDebugNewSqpPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initDebugNewSqpPoseArrayPub() override; \
    void onStopPointPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initStopPointPub() override;\
    void onSubReplanCountThresholdDataState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubReplanCountThresholdDataEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::UInt8* event) override; \
    bool initSubReplanCountThresholdData() override;


namespace wch_design
{
namespace planning
{

class Freespace_plannerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Freespace_plannerBase(RunnableId runnableId, std::string runnableConfig);
    ~Freespace_plannerBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onRouteSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onRouteSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event);
    virtual bool initRouteSub();
    virtual void onOccupancyGridSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOccupancyGridSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event);
    virtual bool initOccupancyGridSub();
    virtual void onScenarioSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onScenarioSubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event);
    virtual bool initScenarioSub();
    virtual void onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdomSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdomSub();
    virtual void onTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initTrajectoryPub();
    virtual void onDebugPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugPoseArrayPub();
    virtual void onParkingStatePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initParkingStatePub();
    virtual void onDebugPartialPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugPartialPoseArrayPub();
    virtual void onSubGoal1State(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubGoal1Event(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initSubGoal1();
    virtual void onSubGoal2State(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubGoal2Event(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initSubGoal2();
    virtual void onSubCuspPointState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubCuspPointEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initSubCuspPoint();
    virtual void onSubControlModeState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubControlModeEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport* event);
    virtual bool initSubControlMode();
    virtual void onSubAutowareStateState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubAutowareStateEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_system_msgs::msg::AutowareState* event);
    virtual bool initSubAutowareState();
    virtual void onSubIsInLaneState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubIsInLaneEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event);
    virtual bool initSubIsInLane();
    virtual void onSubPlanningStatusState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubPlanningStatusEvent(const core::ContextInfo& ctx, const ACRT::kq_msgs::msg::GoalReached* event);
    virtual bool initSubPlanningStatus();
    virtual void onSubControlDataState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubControlDataEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::UInt8* event);
    virtual bool initSubControlData();
    virtual void onSubLaneletMapState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubLaneletMapEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initSubLaneletMap();
    virtual void onEbTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initEbTrajectoryPub();
    virtual void onGoalPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initGoalPub();
    virtual void onPlanningStatePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPlanningStatePub();
    virtual void onClientEngageState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodClientEngageReply(const core::ContextInfo& ctx, acfw::cm::Result result, const ACRT::operation_msgs::srv::EngageReturn* reply);
    virtual bool initClientEngage();
    virtual void onOriginTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initOriginTrajectoryPub();
    virtual void onSqpTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initSqpTrajectoryPub();
    virtual void onNewSqpTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initNewSqpTrajectoryPub();
    virtual void onDebugPartialEbPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugPartialEbPoseArrayPub();
    virtual void onDebugSqpPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugSqpPoseArrayPub();
    virtual void onDebugNewSqpPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initDebugNewSqpPoseArrayPub();
    virtual void onStopPointPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initStopPointPub();
    virtual void onSubReplanCountThresholdDataState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubReplanCountThresholdDataEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::UInt8* event);
    virtual bool initSubReplanCountThresholdData();

protected:
    comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer> m_route_sub_Consumer;
    comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridConsumer> m_occupancy_grid_sub_Consumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::ScenarioConsumer> m_scenario_sub_Consumer;
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odom_sub_Consumer;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectory_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseArrayProvider> m_debug_pose_array_pub_Provider;
    comm::SOAService<ACRT::std_msgs::msg::BoolProvider> m_parking_state_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseArrayProvider> m_debug_partial_pose_array_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_sub_goal1_Consumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_sub_goal2_Consumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_sub_cusp_point_Consumer;
    comm::SOAService<ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReportConsumer> m_sub_control_mode_Consumer;
    comm::SOAService<ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer> m_sub_autoware_state_Consumer;
    comm::SOAService<ACRT::std_msgs::msg::BoolConsumer> m_sub_is_in_lane_Consumer;
    comm::SOAService<ACRT::kq_msgs::msg::GoalReachedConsumer> m_sub_planning_status_Consumer;
    comm::SOAService<ACRT::std_msgs::msg::UInt8Consumer> m_sub_control_data_Consumer;
    comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer> m_sub_lanelet_map_Consumer;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_eb_trajectory_pubProvider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_goal_pub_Provider;
    comm::SOAService<ACRT::std_msgs::msg::BoolProvider> m_planning_state_pub_Provider;
    comm::SOAService<ACRT::operation_msgs::srv::EngageCaller> m_client_engage_Caller;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_origin_trajectory_pub_Provider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_sqp_trajectory_pub_Provider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_new_sqp_trajectory_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseArrayProvider> m_debug_partial_eb_pose_array_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseArrayProvider> m_debug_sqp_pose_array_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseArrayProvider> m_debug_new_sqp_pose_array_pub_Provider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_stop_point_pub_Provider;
    comm::SOAService<ACRT::std_msgs::msg::UInt8Consumer> m_sub_replan_count_threshold_data_Consumer;
};


}
}