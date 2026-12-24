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

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "autoware_auto_vehicle_msgs_ros2_event.h"
#include "autoware_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"
#include "tier4_debug_msgs_ros2_event.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_BEHAVIOR_PATH_PLANNER() \
    void onLaneletroutesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onLaneletroutesubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event) override; \
    bool initLaneletroutesub() override; \
    void onHadmapbinsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onHadmapbinsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initHadmapbinsub() override; \
    void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdometrysub() override; \
    void onAccelerationsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onAccelerationsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event) override; \
    bool initAccelerationsub() override; \
    void onOccupancygridsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOccupancygridsubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event) override; \
    bool initOccupancygridsub() override; \
    void onPredictedobjectssubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPredictedobjectssubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initPredictedobjectssub() override; \
    void onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onScenariosubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event) override; \
    bool initScenariosub() override; \
    void onPathwithlaneidpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPathwithlaneidpub() override; \
    void onPathpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPathpub() override; \
    void onTurnindicatorscommandpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTurnindicatorscommandpub() override; \
    void onHazardlightscommandpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initHazardlightscommandpub() override; \
    void onAvoidancedebugmsgarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initAvoidancedebugmsgarraypub() override; \
    void onLanechangedebugmsgarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initLanechangedebugmsgarraypub() override;\
    void onPosestampedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPosestampedsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initPosestampedsub() override;\
    void onUniformcompactionsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onUniformcompactionsubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Float64* event) override; \
    bool initUniformcompactionsub() override;\
    void onLaterrsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onLaterrsubEvent(const core::ContextInfo& ctx, const ACRT::tier4_debug_msgs::msg::Float32Stamped* event) override; \
    bool initLaterrsub() override; \
    void onPathoptimizerpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPathoptimizerpub() override;

namespace planning
{
namespace behavior_path_planner_
{

class Behavior_path_plannerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~Behavior_path_plannerBase() noexcept = default;

    virtual bool init() noexcept override;

protected:
    virtual void onLaneletroutesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onLaneletroutesubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event);
    virtual bool initLaneletroutesub();
    virtual void onHadmapbinsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onHadmapbinsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initHadmapbinsub();
    virtual void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdometrysub();
    virtual void onAccelerationsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onAccelerationsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event);
    virtual bool initAccelerationsub();
    virtual void onOccupancygridsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOccupancygridsubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::OccupancyGrid* event);
    virtual bool initOccupancygridsub();
    virtual void onPredictedobjectssubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPredictedobjectssubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initPredictedobjectssub();
    virtual void onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onScenariosubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::Scenario* event);
    virtual bool initScenariosub();
    virtual void onPathwithlaneidpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPathwithlaneidpub();
    virtual void onPathpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPathpub();
    virtual void onTurnindicatorscommandpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initTurnindicatorscommandpub();
    virtual void onHazardlightscommandpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initHazardlightscommandpub();
    virtual void onAvoidancedebugmsgarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initAvoidancedebugmsgarraypub();
    virtual void onLanechangedebugmsgarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initLanechangedebugmsgarraypub();
    virtual void onPosestampedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPosestampedsubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initPosestampedsub();
    virtual void onUniformcompactionsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onUniformcompactionsubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Float64* event);
    virtual bool initUniformcompactionsub();
    virtual void onLaterrsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onLaterrsubEvent(const core::ContextInfo& ctx, const ACRT::tier4_debug_msgs::msg::Float32Stamped* event);
    virtual bool initLaterrsub();
    virtual void onPathoptimizerpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPathoptimizerpub();

protected:
    comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer> m_laneletRouteSubConsumer;
    comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer> m_hADMapBinSubConsumer;
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odometrySubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer> m_accelerationSubConsumer;
    comm::SOAService<ACRT::nav_msgs::msg::OccupancyGridConsumer> m_occupancyGridSubConsumer;
    comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer> m_predictedObjectsSubConsumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::ScenarioConsumer> m_scenarioSubConsumer;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdProvider> m_pathWithLaneIdPubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathProvider> m_pathPubProvider;
    comm::SOAService<ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider> m_turnIndicatorsCommandPubProvider;
    comm::SOAService<ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider> m_hazardLightsCommandPubProvider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::AvoidanceDebugMsgArrayProvider> m_avoidanceDebugMsgArrayPubProvider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::LaneChangeDebugMsgArrayProvider> m_laneChangeDebugMsgArrayPubProvider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_poseStampedSubConsumer;
    comm::SOAService<ACRT::std_msgs::msg::Float64Consumer> m_uniformCompactionSubConsumer;
    comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedConsumer> m_laterrSubConsumer;
    comm::SOAService<ACRT::autoware_planning_msgs::msg::PathProvider> m_pathOptimizerPubProvider;
};


}
}
