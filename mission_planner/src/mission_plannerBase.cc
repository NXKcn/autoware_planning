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
#include "mission_plannerBase.h"





namespace planning
{
namespace mission_planner
{

// Service wrapper classes
Mission_plannerBase::~Mission_plannerBase() noexcept = default;
Mission_plannerBase::Mission_plannerBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
}
//Initialize the runnable instance when it starts
bool Mission_plannerBase::init() noexcept
{

    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initOdometrysub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initHadmapbinsub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initPosestampedsub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::ObjectClassificationProvider)
    if (!initMarkerarraypub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::ObjectClassificationProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_adapi_v1_msgs::msg::RouteStateProvider)
    if (!initRoutestatepub())
    {
        ErrorLog("failed to init ACRT::autoware_adapi_v1_msgs::msg::RouteStateProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::LaneletRouteProvider)
    if (!initRoutepub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::LaneletRouteProvider");
        return false;
    }
    // //Initialize the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee)
    // if (!initSrvclearroute())
    // {
    //     ErrorLog("failed to init ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee");
    //     return false;
    // }
    // //Initialize the service(ACRT::autoware_planning_msgs::srv::SetRouteCallee)
    // if (!initSetroute())
    // {
    //     ErrorLog("failed to init ACRT::autoware_planning_msgs::srv::SetRouteCallee");
    //     return false;
    // }
    // //Initialize the service(ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee)
    // if (!initSetroutepoints())
    // {
    //     ErrorLog("failed to init ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee");
    //     return false;
    // }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initPosestampedgoal2sub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initPosestampedstoppointsub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::ScenarioConsumer)
    if (!initScenariosub())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (!initGoal1finepub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (!initGoal2finepub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::Float64Provider)
    if (!initRoutelengthpub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::Float64Provider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer)
    if (!initAutowarestatesub())
    {
        ErrorLog("failed to init ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller)
    if (!initClearroutecli())
    {
        ErrorLog("failed to init ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initPosestampedgoal1sub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::Float64Consumer)
    if (!initSubUniformCompaction())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::Float64Consumer");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (!initScenarioTrajectorySubscriber())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }

    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_odometrySubConsumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (acfw::cm::Result::OK != m_hADMapBinSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_poseStampedSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_perception_msgs::msg::ObjectClassificationProvider)
    if (acfw::cm::Result::OK != m_markerArrayPubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::ObjectClassificationProvider");
        return false;
    }
    //Start the service(ACRT::autoware_adapi_v1_msgs::msg::RouteStateProvider)
    if (acfw::cm::Result::OK != m_routeStatePubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_adapi_v1_msgs::msg::RouteStateProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::LaneletRouteProvider)
    if (acfw::cm::Result::OK != m_routePubProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::LaneletRouteProvider");
        return false;
    }
    //Start the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee)
    // if (acfw::cm::Result::OK != m_srvClearRouteCallee.start())
    // {
    //     ErrorLog("failed to start ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee");
    //     return false;
    // }
    // //Start the service(ACRT::autoware_planning_msgs::srv::SetRouteCallee)
    // if (acfw::cm::Result::OK != m_setRouteCallee.start())
    // {
    //     ErrorLog("failed to start ACRT::autoware_planning_msgs::srv::SetRouteCallee");
    //     return false;
    // }
    // //Start the service(ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee)
    // if (acfw::cm::Result::OK != m_setRoutePointsCallee.start())
    // {
    //     ErrorLog("failed to start ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee");
    //     return false;
    // }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_poseStampedGoal2SubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_poseStampedStopPointSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::ScenarioConsumer)
    if (acfw::cm::Result::OK != m_scenarioSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::ScenarioConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (acfw::cm::Result::OK != m_goal1FinePubProvider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (acfw::cm::Result::OK != m_goal2FinePubProvider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::Float64Provider)
    if (acfw::cm::Result::OK != m_routeLengthPubProvider.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::Float64Provider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer)
    if (acfw::cm::Result::OK != m_autowareStateSubConsumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_system_msgs::msg::AutowareStateConsumer");
        return false;
    }
    //Start the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller)
    if (acfw::cm::Result::OK != m_clearRouteCliCaller.start())
    {
        ErrorLog("failed to start ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_poseStampedGoal1SubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::Float64Consumer)
    if (acfw::cm::Result::OK != m_sub_uniform_compaction_Consumer.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::Float64Consumer");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (acfw::cm::Result::OK != m_scenario_trajectory_subscriber_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Mission_plannerBase::onOdometrysubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_odometrySubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initOdometrysub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("OdometrySub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odometrySubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odometrySubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onOdometrysubState, *this));
        m_odometrySubConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Mission_plannerBase::onOdometrysubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onHadmapbinsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_hADMapBinSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onHadmapbinsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initHadmapbinsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("HADMapBinSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_hADMapBinSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_hADMapBinSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onHadmapbinsubState, *this));
        m_hADMapBinSubConsumer.registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Mission_plannerBase::onHadmapbinsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onPosestampedsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_poseStampedSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onPosestampedsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initPosestampedsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PoseStampedSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_poseStampedSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseStampedSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedsubState, *this));
        m_poseStampedSubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}



//It will be called when the state of the service is changed
void Mission_plannerBase::onMarkerarraypubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_perception_msgs::msg::ObjectClassification is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initMarkerarraypub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("MarkerArrayPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_markerArrayPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_markerArrayPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onMarkerarraypubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onRoutestatepubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_adapi_v1_msgs::msg::RouteState is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initRoutestatepub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("RouteStatePub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_routeStatePubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_routeStatePubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onRoutestatepubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onRoutepubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::LaneletRoute is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initRoutepub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("RoutePub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_routePubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_routePubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onRoutepubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee) is changed
void Mission_plannerBase::onSrvclearrouteState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee ACRT::autoware_adapi_v1_msgs::srv::ClearRoute is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCallee)
void Mission_plannerBase::onCallMethodSrvclearroute(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams* param)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initSrvclearroute()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("SrvClearRoute",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("callee spec is %s.", spec);
    auto res = m_srvClearRouteCallee.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_srvClearRouteCallee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onSrvclearrouteState, *this));
        m_srvClearRouteCallee.registerHandler<ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams>(utils::FunctionBuilder(&Mission_plannerBase::onCallMethodSrvclearroute, *this));
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::autoware_planning_msgs::srv::SetRouteCallee) is changed
void Mission_plannerBase::onSetrouteState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee ACRT::autoware_planning_msgs::srv::SetRoute is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(ACRT::autoware_planning_msgs::srv::SetRouteCallee)
void Mission_plannerBase::onCallMethodSetroute(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::autoware_planning_msgs::srv::SetRouteParams* param)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initSetroute()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("SetRoute",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("callee spec is %s.", spec);
    auto res = m_setRouteCallee.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_setRouteCallee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onSetrouteState, *this));
        m_setRouteCallee.registerHandler<ACRT::autoware_planning_msgs::srv::SetRouteParams>(utils::FunctionBuilder(&Mission_plannerBase::onCallMethodSetroute, *this));
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee) is changed
void Mission_plannerBase::onSetroutepointsState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee ACRT::autoware_adapi_v1_msgs::srv::SetRoutePoints is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsCallee)
void Mission_plannerBase::onCallMethodSetroutepoints(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsParams* param)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initSetroutepoints()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("SetRoutePoints",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("callee spec is %s.", spec);
    auto res = m_setRoutePointsCallee.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_setRoutePointsCallee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onSetroutepointsState, *this));
        m_setRoutePointsCallee.registerHandler<ACRT::autoware_adapi_v1_msgs::srv::SetRoutePointsParams>(utils::FunctionBuilder(&Mission_plannerBase::onCallMethodSetroutepoints, *this));
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onPosestampedgoal2subState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_poseStampedGoal2SubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onPosestampedgoal2subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initPosestampedgoal2sub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PoseStampedGoal2Sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_poseStampedGoal2SubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseStampedGoal2SubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedgoal2subState, *this));
        m_poseStampedGoal2SubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedgoal2subEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onPosestampedstoppointsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_poseStampedStopPointSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onPosestampedstoppointsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initPosestampedstoppointsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PoseStampedStopPointSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_poseStampedStopPointSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseStampedStopPointSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedstoppointsubState, *this));
        m_poseStampedStopPointSubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedstoppointsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onScenariosubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::tier4_planning_msgs::msg::Scenario is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::tier4_planning_msgs::msg::Scenario consumer due service stopped");
        m_scenarioSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onScenariosubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initScenariosub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ScenarioSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_scenarioSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_scenarioSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onScenariosubState, *this));
        m_scenarioSubConsumer.registerHandler<ACRT::tier4_planning_msgs::msg::Scenario>(
            utils::FunctionBuilder(&Mission_plannerBase::onScenariosubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onGoal1finepubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initGoal1finepub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("Goal1FinePub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_goal1FinePubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal1FinePubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onGoal1finepubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onGoal2finepubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initGoal2finepub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("Goal2FinePub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_goal2FinePubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal2FinePubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onGoal2finepubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onRoutelengthpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initRoutelengthpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("RouteLengthPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_routeLengthPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_routeLengthPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onRoutelengthpubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onAutowarestatesubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_system_msgs::msg::AutowareState is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_system_msgs::msg::AutowareState consumer due service stopped");
        m_autowareStateSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onAutowarestatesubEvent(const core::ContextInfo&, const ACRT::autoware_auto_system_msgs::msg::AutowareState*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initAutowarestatesub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("AutowareStateSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_autowareStateSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_autowareStateSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onAutowarestatesubState, *this));
        m_autowareStateSubConsumer.registerHandler<ACRT::autoware_auto_system_msgs::msg::AutowareState>(
            utils::FunctionBuilder(&Mission_plannerBase::onAutowarestatesubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller) is changed
void Mission_plannerBase::onClearroutecliState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCaller ACRT::autoware_adapi_v1_msgs::srv::ClearRoute is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_adapi_v1_msgs::srv::ClearRoute caller due service stopped");
        m_clearRouteCliCaller.start();
    }
}


//It will be called when the calling method(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller) returns
void Mission_plannerBase::onCallMethodClearroutecliReply(const core::ContextInfo&, acfw::cm::Result result, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteReturn* reply)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initClearroutecli()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ClearRouteCli",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("caller spec is %s.", spec);
    auto res = m_clearRouteCliCaller.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_clearRouteCliCaller.registerHandler<acfw::cm::Service::State>(utils::FunctionBuilder(&Mission_plannerBase::onClearroutecliState, *this));
    }
    else
    {
        ErrorLog("Fails to create method caller service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onPosestampedgoal1subState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_poseStampedGoal1SubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onPosestampedgoal1subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initPosestampedgoal1sub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PoseStampedGoal1Sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_poseStampedGoal1SubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseStampedGoal1SubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedgoal1subState, *this));
        m_poseStampedGoal1SubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Mission_plannerBase::onPosestampedgoal1subEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Mission_plannerBase::onSubUniformCompactionState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::std_msgs::msg::Float64 consumer due service stopped");
        m_sub_uniform_compaction_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onSubUniformCompactionEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Float64*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initSubUniformCompaction()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_uniform_compaction_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_uniform_compaction_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_uniform_compaction_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onSubUniformCompactionState, *this));
        m_sub_uniform_compaction_Consumer.registerHandler<ACRT::std_msgs::msg::Float64>(
            utils::FunctionBuilder(&Mission_plannerBase::onSubUniformCompactionEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void Mission_plannerBase::onScenarioTrajectorySubscriberState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_auto_planning_msgs::msg::Trajectory consumer due service stopped");
        m_scenario_trajectory_subscriber_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Mission_plannerBase::onScenarioTrajectorySubscriberEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory*)
{
    // Sub Class Mission_planner should override it by need
}


//It will be called when the body context is initialized
bool Mission_plannerBase::initScenarioTrajectorySubscriber()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("scenario_trajectory_subscriber_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_scenario_trajectory_subscriber_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_scenario_trajectory_subscriber_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Mission_plannerBase::onScenarioTrajectorySubscriberState, *this));
        m_scenario_trajectory_subscriber_Consumer.registerHandler<ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(&Mission_plannerBase::onScenarioTrajectorySubscriberEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}



}
}