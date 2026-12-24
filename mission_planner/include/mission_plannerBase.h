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
#include "geometry_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"
#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "autoware_adapi_v1_msgs_ros2_event.h"
#include "autoware_adapi_v1_msgs_ros2_method.h"
#include "autoware_planning_msgs_ros2_event.h"
#include "autoware_planning_msgs_ros2_method.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"
#include "autoware_auto_system_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "acfw/rte/comm/Cm.h"

using namespace acfw::rte;


#define SOA_CALLBACK_DECLARE_FOR_MISSION_PLANNER() \
    void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdometrysub() override; \
    void onMarkerarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initMarkerarraypub() override; \
    void onHadmapbinsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onHadmapbinsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initHadmapbinsub() override; \
    void onPosestampedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPosestampedsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initPosestampedsub() override;\
    void onRoutestatepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initRoutestatepub() override; \
    void onRoutepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initRoutepub() override; \
    void onSrvclearrouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodSrvclearroute(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams* param) override; \
    bool initSrvclearroute() override; \
    void onSetrouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodSetroute(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::autoware_planning_msgs::srv::SetRouteParams* param) override; \
    bool initSetroute() override; \
    void onSetroutepointsState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodSetroutepoints(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsParams* param) override; \
    bool initSetroutepoints() override;\
    void onPosestampedgoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPosestampedgoal2subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initPosestampedgoal2sub() override; \
    void onPosestampedstoppointsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPosestampedstoppointsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initPosestampedstoppointsub() override; \
    void onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onScenariosubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event) override; \
    bool initScenariosub() override; \
    void onGoal1finepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initGoal1finepub() override; \
    void onGoal2finepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initGoal2finepub() override; \
    void onRoutelengthpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initRoutelengthpub() override; \
    void onAutowarestatesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onAutowarestatesubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_system_msgs::msg::AutowareState* event) override; \
    bool initAutowarestatesub() override;\
    void onClearroutecliState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodClearroutecliReply(const core::ContextInfo& ctx, acfw::cm::Result result, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteReturn* reply) override; \
    bool initClearroutecli() override; \
    void onPosestampedgoal1subState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPosestampedgoal1subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initPosestampedgoal1sub() override;\
    void onSubUniformCompactionState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onSubUniformCompactionEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Float64* event) override; \
    bool initSubUniformCompaction() override;\
    void onScenarioTrajectorySubscriberState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onScenarioTrajectorySubscriberEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) override; \
    bool initScenarioTrajectorySubscriber() override;


namespace planning
{
namespace mission_planner
{

class Mission_plannerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Mission_plannerBase(RunnableId runnableId, std::string runnableConfig);
    ~Mission_plannerBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdometrysub();
    virtual void onMarkerarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initMarkerarraypub();
    virtual void onHadmapbinsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onHadmapbinsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initHadmapbinsub();
    virtual void onPosestampedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPosestampedsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initPosestampedsub();
    virtual void onRoutestatepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initRoutestatepub();
    virtual void onRoutepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initRoutepub();
    virtual void onSrvclearrouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodSrvclearroute(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams* param);
    virtual bool initSrvclearroute();
    virtual void onSetrouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodSetroute(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::autoware_planning_msgs::srv::SetRouteParams* param);
    virtual bool initSetroute();
    virtual void onSetroutepointsState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodSetroutepoints(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsParams* param);
    virtual bool initSetroutepoints();
    virtual void onPosestampedgoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPosestampedgoal2subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initPosestampedgoal2sub();
    virtual void onPosestampedstoppointsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPosestampedstoppointsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initPosestampedstoppointsub();
    virtual void onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onScenariosubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event);
    virtual bool initScenariosub();
    virtual void onGoal1finepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initGoal1finepub();
    virtual void onGoal2finepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initGoal2finepub();
    virtual void onRoutelengthpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initRoutelengthpub();
    virtual void onAutowarestatesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onAutowarestatesubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_system_msgs::msg::AutowareState* event);
    virtual bool initAutowarestatesub();
    virtual void onClearroutecliState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodClearroutecliReply(const core::ContextInfo& ctx, acfw::cm::Result result, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteReturn* reply);
    virtual bool initClearroutecli();
    virtual void onPosestampedgoal1subState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPosestampedgoal1subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initPosestampedgoal1sub();
    virtual void onSubUniformCompactionState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onSubUniformCompactionEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Float64* event);
    virtual bool initSubUniformCompaction();
    virtual void onScenarioTrajectorySubscriberState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onScenarioTrajectorySubscriberEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
    virtual bool initScenarioTrajectorySubscriber();

protected:
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odometrySubConsumer;
    comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_markerArrayPubProvider;
    comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer> m_hADMapBinSubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_poseStampedSubConsumer;
    comm::SOAService<ACRT::autoware_adapi_v1_msgs::msg::RouteStateProvider> m_routeStatePubProvider;
    comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteProvider> m_routePubProvider;
    comm::SOAService<ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee> m_srvClearRouteCallee;
    comm::SOAService<ACRT::autoware_planning_msgs::srv::SetRouteCallee> m_setRouteCallee;
    comm::SOAService<ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee> m_setRoutePointsCallee;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_poseStampedGoal2SubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_poseStampedStopPointSubConsumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::ScenarioConsumer> m_scenarioSubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_goal1FinePubProvider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_goal2FinePubProvider;
    comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_routeLengthPubProvider;
    comm::SOAService<ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer> m_autowareStateSubConsumer;
    comm::SOAService<ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller> m_clearRouteCliCaller;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_poseStampedGoal1SubConsumer;
    comm::SOAService<ACRT::std_msgs::msg::Float64Consumer> m_sub_uniform_compaction_Consumer;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer> m_scenario_trajectory_subscriber_Consumer;
};


}
}