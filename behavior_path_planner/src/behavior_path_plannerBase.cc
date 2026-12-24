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

#include <chrono>
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "behavior_path_plannerBase.h"

#include <iostream>

namespace planning
{
namespace behavior_path_planner_
{

//Initialize the runnable instance when it starts
bool Behavior_path_plannerBase::init() noexcept
{

    //Initialize the service(autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (!initLaneletroutesub())
    {
        ErrorLog("failed to init autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }
    //Initialize the service(autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initHadmapbinsub())
    {
        ErrorLog("failed to init autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(nav_msgs::msg::OdometryConsumer)
    if (!initOdometrysub())
    {
        ErrorLog("failed to init nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(geometry_msgs::msg::AccelWithCovarianceStampedConsumer)
    if (!initAccelerationsub())
    {
        ErrorLog("failed to init geometry_msgs::msg::AccelWithCovarianceStampedConsumer");
        return false;
    }
    //Initialize the service(nav_msgs::msg::OccupancyGridConsumer)
    if (!initOccupancygridsub())
    {
        ErrorLog("failed to init nav_msgs::msg::OccupancyGridConsumer");
        return false;
    }
    //Initialize the service(autoware_auto_perception_msgs::msg::PredictedObjectsConsumer)
    if (!initPredictedobjectssub())
    {
        ErrorLog("failed to init autoware_auto_perception_msgs::msg::PredictedObjectsConsumer");
        return false;
    }
    //Initialize the service(tier4_planning_msgs::msg::ScenarioConsumer)
    if (!initScenariosub())
    {
        ErrorLog("failed to init tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Initialize the service(autoware_auto_planning_msgs::msg::PathWithLaneIdProvider)
    if (!initPathwithlaneidpub())
    {
        ErrorLog("failed to init autoware_auto_planning_msgs::msg::PathWithLaneIdProvider");
        return false;
    }
    //Initialize the service(autoware_auto_planning_msgs::msg::PathProvider)
    if (!initPathpub())
    {
        ErrorLog("failed to init autoware_auto_planning_msgs::msg::PathProvider");
        return false;
    }
    //Initialize the service(autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider)
    if (!initTurnindicatorscommandpub())
    {
        ErrorLog("failed to init autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommandProvider");
        return false;
    }
    //Initialize the service(autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider)
    if (!initHazardlightscommandpub())
    {
        ErrorLog("failed to init autoware_auto_vehicle_msgs::msg::HazardLightsCommandProvider");
        return false;
    }
    //Initialize the service(tier4_planning_msgs::msg::AvoidanceDebugMsgArrayProvider)
    if (!initAvoidancedebugmsgarraypub())
    {
        ErrorLog("failed to init tier4_planning_msgs::msg::AvoidanceDebugMsgArrayProvider");
        return false;
    }
    //Initialize the service(tier4_planning_msgs::msg::LaneChangeDebugMsgArrayProvider)
    if (!initLanechangedebugmsgarraypub())
    {
        ErrorLog("failed to init tier4_planning_msgs::msg::LaneChangeDebugMsgArrayProvider");
        return false;
    }
    //Initialize the service(geometry_msgs::msg::PoseStampedConsumer)
    if (!initPosestampedsub())
    {
        ErrorLog("failed to init geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(std_msgs::msg::Float64Consumer)
    if (!initUniformcompactionsub())
    {
        ErrorLog("failed to init std_msgs::msg::Float64Consumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_debug_msgs::msg::Float32StampedConsumer)
    if (!initLaterrsub())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::Float32StampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::PathProvider)
    if (!initPathoptimizerpub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::PathProvider");
        return false;
    }
    return true;
}

//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onLaneletroutesubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_planning_msgs::msg::LaneletRoute is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_planning_msgs::msg::LaneletRoute consumer due service stopped");
        m_laneletRouteSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onLaneletroutesubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initLaneletroutesub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("LaneletRouteSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_laneletRouteSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_laneletRouteSubConsumer.enableStateInSchedule();
        m_laneletRouteSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_laneletRouteSubConsumer.setPriority(comm::Priority::Medium);
        m_laneletRouteSubConsumer.setWeight(1);
        m_laneletRouteSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onLaneletroutesubState, *this));
        m_laneletRouteSubConsumer.registerHandler<ACRT::autoware_planning_msgs::msg::LaneletRoute>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onLaneletroutesubEvent, *this));
        res = m_laneletRouteSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onHadmapbinsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_hADMapBinSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onHadmapbinsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initHadmapbinsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("HADMapBinSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_hADMapBinSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_hADMapBinSubConsumer.enableStateInSchedule();
        m_hADMapBinSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_hADMapBinSubConsumer.setPriority(comm::Priority::Medium);
        m_hADMapBinSubConsumer.setWeight(1);
        m_hADMapBinSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onHadmapbinsubState, *this));
        m_hADMapBinSubConsumer.registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onHadmapbinsubEvent, *this));
        res = m_hADMapBinSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onOdometrysubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start nav_msgs::msg::Odometry consumer due service stopped");
        m_odometrySubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initOdometrysub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("OdometrySub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odometrySubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odometrySubConsumer.enableStateInSchedule();
        m_odometrySubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_odometrySubConsumer.setPriority(comm::Priority::Medium);
        m_odometrySubConsumer.setWeight(1);
        m_odometrySubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onOdometrysubState, *this));
        m_odometrySubConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onOdometrysubEvent, *this));
        res = m_odometrySubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onAccelerationsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer geometry_msgs::msg::AccelWithCovarianceStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start geometry_msgs::msg::AccelWithCovarianceStamped consumer due service stopped");
        m_accelerationSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onAccelerationsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initAccelerationsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("AccelerationSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_accelerationSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_accelerationSubConsumer.enableStateInSchedule();
        m_accelerationSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_accelerationSubConsumer.setPriority(comm::Priority::Medium);
        m_accelerationSubConsumer.setWeight(1);
        m_accelerationSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onAccelerationsubState, *this));
        m_accelerationSubConsumer.registerHandler<ACRT::geometry_msgs::msg::AccelWithCovarianceStamped>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onAccelerationsubEvent, *this));
        res = m_accelerationSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onOccupancygridsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer nav_msgs::msg::OccupancyGrid is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start nav_msgs::msg::OccupancyGrid consumer due service stopped");
        m_occupancyGridSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onOccupancygridsubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initOccupancygridsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("OccupancyGridSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_occupancyGridSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_occupancyGridSubConsumer.enableStateInSchedule();
        m_occupancyGridSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_occupancyGridSubConsumer.setPriority(comm::Priority::Medium);
        m_occupancyGridSubConsumer.setWeight(1);
        m_occupancyGridSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onOccupancygridsubState, *this));
        m_occupancyGridSubConsumer.registerHandler<ACRT::nav_msgs::msg::OccupancyGrid>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onOccupancygridsubEvent, *this));
        res = m_occupancyGridSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onPredictedobjectssubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_auto_perception_msgs::msg::PredictedObjects is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_auto_perception_msgs::msg::PredictedObjects consumer due service stopped");
        m_predictedObjectsSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onPredictedobjectssubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initPredictedobjectssub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PredictedObjectsSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_predictedObjectsSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_predictedObjectsSubConsumer.enableStateInSchedule();
        m_predictedObjectsSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_predictedObjectsSubConsumer.setPriority(comm::Priority::Medium);
        m_predictedObjectsSubConsumer.setWeight(1);
        m_predictedObjectsSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPredictedobjectssubState, *this));
        m_predictedObjectsSubConsumer.registerHandler<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPredictedobjectssubEvent, *this));
        res = m_predictedObjectsSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onScenariosubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer tier4_planning_msgs::msg::Scenario is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start tier4_planning_msgs::msg::Scenario consumer due service stopped");
        m_scenarioSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onScenariosubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initScenariosub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ScenarioSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_scenarioSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_scenarioSubConsumer.enableStateInSchedule();
        m_scenarioSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_scenarioSubConsumer.setPriority(comm::Priority::Medium);
        m_scenarioSubConsumer.setWeight(1);
        m_scenarioSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onScenariosubState, *this));
        m_scenarioSubConsumer.registerHandler<ACRT::tier4_planning_msgs::msg::Scenario>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onScenariosubEvent, *this));
        res = m_scenarioSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onPathwithlaneidpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::PathWithLaneId is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initPathwithlaneidpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PathWithLaneIdPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pathWithLaneIdPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pathWithLaneIdPubProvider.enableStateInSchedule();
        m_pathWithLaneIdPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pathWithLaneIdPubProvider.setPriority(comm::Priority::Medium);
        m_pathWithLaneIdPubProvider.setWeight(1);
        m_pathWithLaneIdPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPathwithlaneidpubState, *this));
        res = m_pathWithLaneIdPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onPathpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initPathpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PathPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pathPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pathPubProvider.enableStateInSchedule();
        m_pathPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pathPubProvider.setPriority(comm::Priority::Medium);
        m_pathPubProvider.setWeight(1);
        m_pathPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPathpubState, *this));
        res = m_pathPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onTurnindicatorscommandpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initTurnindicatorscommandpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("TurnIndicatorsCommandPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_turnIndicatorsCommandPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_turnIndicatorsCommandPubProvider.enableStateInSchedule();
        m_turnIndicatorsCommandPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_turnIndicatorsCommandPubProvider.setPriority(comm::Priority::Medium);
        m_turnIndicatorsCommandPubProvider.setWeight(1);
        m_turnIndicatorsCommandPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onTurnindicatorscommandpubState, *this));
        res = m_turnIndicatorsCommandPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onHazardlightscommandpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_auto_vehicle_msgs::msg::HazardLightsCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initHazardlightscommandpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("HazardLightsCommandPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_hazardLightsCommandPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_hazardLightsCommandPubProvider.enableStateInSchedule();
        m_hazardLightsCommandPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_hazardLightsCommandPubProvider.setPriority(comm::Priority::Medium);
        m_hazardLightsCommandPubProvider.setWeight(1);
        m_hazardLightsCommandPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onHazardlightscommandpubState, *this));
        res = m_hazardLightsCommandPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onAvoidancedebugmsgarraypubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider tier4_planning_msgs::msg::AvoidanceDebugMsgArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initAvoidancedebugmsgarraypub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("AvoidanceDebugMsgArrayPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_avoidanceDebugMsgArrayPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_avoidanceDebugMsgArrayPubProvider.enableStateInSchedule();
        m_avoidanceDebugMsgArrayPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_avoidanceDebugMsgArrayPubProvider.setPriority(comm::Priority::Medium);
        m_avoidanceDebugMsgArrayPubProvider.setWeight(1);
        m_avoidanceDebugMsgArrayPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onAvoidancedebugmsgarraypubState, *this));
        res = m_avoidanceDebugMsgArrayPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onLanechangedebugmsgarraypubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider tier4_planning_msgs::msg::LaneChangeDebugMsgArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initLanechangedebugmsgarraypub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("LaneChangeDebugMsgArrayPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_laneChangeDebugMsgArrayPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_laneChangeDebugMsgArrayPubProvider.enableStateInSchedule();
        m_laneChangeDebugMsgArrayPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_laneChangeDebugMsgArrayPubProvider.setPriority(comm::Priority::Medium);
        m_laneChangeDebugMsgArrayPubProvider.setWeight(1);
        m_laneChangeDebugMsgArrayPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onLanechangedebugmsgarraypubState, *this));
        res = m_laneChangeDebugMsgArrayPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onPosestampedsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer tier4_planning_msgs::msg::Scenario is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start tier4_planning_msgs::msg::Scenario consumer due service stopped");
        m_scenarioSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onPosestampedsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initPosestampedsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PosestampedSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_poseStampedSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseStampedSubConsumer.enableStateInSchedule();
        m_poseStampedSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_poseStampedSubConsumer.setPriority(comm::Priority::Medium);
        m_poseStampedSubConsumer.setWeight(1);
        m_poseStampedSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPosestampedsubState, *this));
        m_poseStampedSubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPosestampedsubEvent, *this));
        res = m_poseStampedSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}



//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onUniformcompactionsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start std_msgs::msg::Float64 consumer due service stopped");
        m_uniformCompactionSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onUniformcompactionsubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Float64*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initUniformcompactionsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("UniformCompactionSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_uniformCompactionSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_uniformCompactionSubConsumer.enableStateInSchedule();
        m_uniformCompactionSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_uniformCompactionSubConsumer.setPriority(comm::Priority::Medium);
        m_uniformCompactionSubConsumer.setWeight(1);
        m_uniformCompactionSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onUniformcompactionsubState, *this));
        m_uniformCompactionSubConsumer.registerHandler<ACRT::std_msgs::msg::Float64>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onUniformcompactionsubEvent, *this));
        res = m_uniformCompactionSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onLaterrsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_debug_msgs::msg::Float32Stamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_debug_msgs::msg::Float32Stamped consumer due service stopped");
        m_laterrSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Behavior_path_plannerBase::onLaterrsubEvent(const core::ContextInfo&, const ACRT::tier4_debug_msgs::msg::Float32Stamped*)
{
    // Sub Class Behavior_path_planner should override it by need
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initLaterrsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("LaterrSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_laterrSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_laterrSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onLaterrsubState, *this));
        m_laterrSubConsumer.registerHandler<ACRT::tier4_debug_msgs::msg::Float32Stamped>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onLaterrsubEvent, *this));
        res = m_laterrSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Behavior_path_plannerBase::onPathoptimizerpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Behavior_path_plannerBase::initPathoptimizerpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PathOptimizerPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pathOptimizerPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pathOptimizerPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Behavior_path_plannerBase::onPathoptimizerpubState, *this));
        res = m_pathOptimizerPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


}
}
