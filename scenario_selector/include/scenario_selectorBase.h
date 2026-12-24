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
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

#include "tier4_planning_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "autoware_auto_mapping_msgs_ros2_event.h"
#include "autoware_planning_msgs_ros2_event.h"
#include "nav_msgs_ros2_event.h"
#include "std_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"
#include "kq_msgs_ros2_event.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_SCENARIO_SELECTOR() \
    void onScenariopubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initScenariopub() override; \
    void onTrajectorypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectorypub() override; \
    void onLanedrivingtrajectorysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onLanedrivingtrajectorysubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) override; \
    bool initLanedrivingtrajectorysub() override; \
    void onParkingtrajectorysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onParkingtrajectorysubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) override; \
    bool initParkingtrajectorysub() override; \
    void onVectormapsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onVectormapsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event) override; \
    bool initVectormapsub() override; \
    void onRoutesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onRoutesubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event) override; \
    bool initRoutesub() override; \
    void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initOdometrysub() override; \
    void onParkingcompletedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onParkingcompletedsubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event) override; \
    bool initParkingcompletedsub() override;\
    void onGoal1subState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onGoal1subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initGoal1sub() override; \
    void onGoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onGoal2subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initGoal2sub() override; \
    void onIsinlanepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initIsinlanepub() override; \
    void onGoalpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initGoalpub() override; \
    void onPoseinmappubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPoseinmappub() override;

namespace planning
{
namespace scenario_selector
{

class Scenario_selectorBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~Scenario_selectorBase() noexcept = default;

    virtual bool init() noexcept override;

protected:
    virtual void onScenariopubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initScenariopub();
    virtual void onTrajectorypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initTrajectorypub();
    virtual void onLanedrivingtrajectorysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onLanedrivingtrajectorysubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
    virtual bool initLanedrivingtrajectorysub();
    virtual void onParkingtrajectorysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onParkingtrajectorysubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
    virtual bool initParkingtrajectorysub();
    virtual void onVectormapsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onVectormapsubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event);
    virtual bool initVectormapsub();
    virtual void onRoutesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onRoutesubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event);
    virtual bool initRoutesub();
    virtual void onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onOdometrysubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initOdometrysub();
    virtual void onParkingcompletedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onParkingcompletedsubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event);
    virtual bool initParkingcompletedsub();
    virtual void onGoal1subState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onGoal1subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initGoal1sub();
    virtual void onGoal2subState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onGoal2subEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initGoal2sub();
    virtual void onIsinlanepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initIsinlanepub();
    virtual void onGoalpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initGoalpub();
    virtual void onPoseinmappubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPoseinmappub();

protected:
    comm::SOAService<ACRT::tier4_planning_msgs::msg::ScenarioProvider> m_scenarioPubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_trajectoryPubProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer> m_laneDrivingTrajectorySubConsumer;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer> m_parkingTrajectorySubConsumer;
    comm::SOAService<ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer> m_vectorMapSubConsumer;
    comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer> m_routeSubConsumer;
    comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer> m_odometrySubConsumer;
    comm::SOAService<ACRT::std_msgs::msg::BoolConsumer> m_parkingCompletedSubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_goal1SubConsumer;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer> m_goal2SubConsumer;
    comm::SOAService<ACRT::std_msgs::msg::BoolProvider> m_isInLanePubProvider;
    comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_goalPubProvider;
    comm::SOAService<ACRT::kq_msgs::msg::PoseInMapProvider> m_poseInMapPubProvider;
};


}
}