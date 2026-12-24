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
#include "scenario_selectorBase.h"


namespace planning
{
namespace scenario_selector
{

//Initialize the runnable instance when it starts
bool Scenario_selectorBase::init() noexcept
{

    //Initialize the service(tier4_planning_msgs::msg::ScenarioProvider)
    if (!initScenariopub())
    {
        ErrorLog("failed to init tier4_planning_msgs::msg::ScenarioProvider");
        return false;
    }
    //Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajectorypub())
    {
        ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (!initLanedrivingtrajectorysub())
    {
        ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Initialize the service(autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (!initParkingtrajectorysub())
    {
        ErrorLog("failed to init autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Initialize the service(autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (!initVectormapsub())
    {
        ErrorLog("failed to init autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Initialize the service(autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (!initRoutesub())
    {
        ErrorLog("failed to init autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }
    //Initialize the service(nav_msgs::msg::OdometryConsumer)
    if (!initOdometrysub())
    {
        ErrorLog("failed to init nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(std_msgs::msg::BoolConsumer)
    if (!initParkingcompletedsub())
    {
        ErrorLog("failed to init std_msgs::msg::BoolConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initGoal1sub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (!initGoal2sub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Initialize the service(ACRT::std_msgs::msg::BoolProvider)
    if (!initIsinlanepub())
    {
        ErrorLog("failed to init ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Initialize the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (!initGoalpub())
    {
        ErrorLog("failed to init ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::kq_msgs::msg::PoseInMapProvider)
    if (!initPoseinmappub())
    {
        ErrorLog("failed to init ACRT::kq_msgs::msg::PoseInMapProvider");
        return false;
    }

    //Start the service(tier4_planning_msgs::msg::ScenarioProvider)
    if (acfw::cm::Result::OK != m_scenarioPubProvider.start())
    {
        ErrorLog("failed to start tier4_planning_msgs::msg::ScenarioProvider");
        return false;
    }
    //Start the service(autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_trajectoryPubProvider.start())
    {
        ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (acfw::cm::Result::OK != m_laneDrivingTrajectorySubConsumer.start())
    {
        ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Start the service(autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (acfw::cm::Result::OK != m_parkingTrajectorySubConsumer.start())
    {
        ErrorLog("failed to start autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    //Start the service(autoware_auto_mapping_msgs::msg::HADMapBinConsumer)
    if (acfw::cm::Result::OK != m_vectorMapSubConsumer.start())
    {
        ErrorLog("failed to start autoware_auto_mapping_msgs::msg::HADMapBinConsumer");
        return false;
    }
    //Start the service(autoware_planning_msgs::msg::LaneletRouteConsumer)
    if (acfw::cm::Result::OK != m_routeSubConsumer.start())
    {
        ErrorLog("failed to start autoware_planning_msgs::msg::LaneletRouteConsumer");
        return false;
    }
    //Start the service(nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_odometrySubConsumer.start())
    {
        ErrorLog("failed to start nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(std_msgs::msg::BoolConsumer)
    if (acfw::cm::Result::OK != m_parkingCompletedSubConsumer.start())
    {
        ErrorLog("failed to start std_msgs::msg::BoolConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_goal1SubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedConsumer)
    if (acfw::cm::Result::OK != m_goal2SubConsumer.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedConsumer");
        return false;
    }
    //Start the service(ACRT::std_msgs::msg::BoolProvider)
    if (acfw::cm::Result::OK != m_isInLanePubProvider.start())
    {
        ErrorLog("failed to start ACRT::std_msgs::msg::BoolProvider");
        return false;
    }
    //Start the service(ACRT::geometry_msgs::msg::PoseStampedProvider)
    if (acfw::cm::Result::OK != m_goalPubProvider.start())
    {
        ErrorLog("failed to start ACRT::geometry_msgs::msg::PoseStampedProvider");
        return false;
    }
    //Start the service(ACRT::kq_msgs::msg::PoseInMapProvider)
    if (acfw::cm::Result::OK != m_poseInMapPubProvider.start())
    {
        ErrorLog("failed to start ACRT::kq_msgs::msg::PoseInMapProvider");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Scenario_selectorBase::onScenariopubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider tier4_planning_msgs::msg::Scenario is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initScenariopub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ScenarioPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_scenarioPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_scenarioPubProvider.enableStateInSchedule();
        m_scenarioPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_scenarioPubProvider.setPriority(comm::Priority::Medium);
        m_scenarioPubProvider.setWeight(1);
        m_scenarioPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onScenariopubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onTrajectorypubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initTrajectorypub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("TrajectoryPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_trajectoryPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_trajectoryPubProvider.enableStateInSchedule();
        m_trajectoryPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_trajectoryPubProvider.setPriority(comm::Priority::Medium);
        m_trajectoryPubProvider.setWeight(1);
        m_trajectoryPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onTrajectorypubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onLanedrivingtrajectorysubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_auto_planning_msgs::msg::Trajectory consumer due service stopped");
        m_laneDrivingTrajectorySubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onLanedrivingtrajectorysubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initLanedrivingtrajectorysub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("LaneDrivingTrajectorySub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_laneDrivingTrajectorySubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_laneDrivingTrajectorySubConsumer.enableStateInSchedule();
        m_laneDrivingTrajectorySubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_laneDrivingTrajectorySubConsumer.setPriority(comm::Priority::Medium);
        m_laneDrivingTrajectorySubConsumer.setWeight(1);
        m_laneDrivingTrajectorySubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onLanedrivingtrajectorysubState, *this));
        m_laneDrivingTrajectorySubConsumer.registerHandler<ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(&Scenario_selectorBase::onLanedrivingtrajectorysubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onParkingtrajectorysubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_auto_planning_msgs::msg::Trajectory consumer due service stopped");
        m_parkingTrajectorySubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onParkingtrajectorysubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initParkingtrajectorysub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ParkingTrajectorySub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_parkingTrajectorySubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_parkingTrajectorySubConsumer.enableStateInSchedule();
        m_parkingTrajectorySubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_parkingTrajectorySubConsumer.setPriority(comm::Priority::Medium);
        m_parkingTrajectorySubConsumer.setWeight(1);
        m_parkingTrajectorySubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onParkingtrajectorysubState, *this));
        m_parkingTrajectorySubConsumer.registerHandler<ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(&Scenario_selectorBase::onParkingtrajectorysubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onVectormapsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_auto_mapping_msgs::msg::HADMapBin is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_auto_mapping_msgs::msg::HADMapBin consumer due service stopped");
        m_vectorMapSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onVectormapsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initVectormapsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("VectorMapSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_vectorMapSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_vectorMapSubConsumer.enableStateInSchedule();
        m_vectorMapSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_vectorMapSubConsumer.setPriority(comm::Priority::Medium);
        m_vectorMapSubConsumer.setWeight(1);
        m_vectorMapSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onVectormapsubState, *this));
        m_vectorMapSubConsumer.registerHandler<ACRT::autoware_auto_mapping_msgs::msg::HADMapBin>(
            utils::FunctionBuilder(&Scenario_selectorBase::onVectormapsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onRoutesubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_planning_msgs::msg::LaneletRoute is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_planning_msgs::msg::LaneletRoute consumer due service stopped");
        m_routeSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onRoutesubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initRoutesub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("RouteSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_routeSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_routeSubConsumer.enableStateInSchedule();
        m_routeSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_routeSubConsumer.setPriority(comm::Priority::Medium);
        m_routeSubConsumer.setWeight(1);
        m_routeSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onRoutesubState, *this));
        m_routeSubConsumer.registerHandler<ACRT::autoware_planning_msgs::msg::LaneletRoute>(
            utils::FunctionBuilder(&Scenario_selectorBase::onRoutesubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onOdometrysubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start nav_msgs::msg::Odometry consumer due service stopped");
        m_odometrySubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initOdometrysub()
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
            utils::FunctionBuilder(&Scenario_selectorBase::onOdometrysubState, *this));
        m_odometrySubConsumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Scenario_selectorBase::onOdometrysubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onParkingcompletedsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start std_msgs::msg::Bool consumer due service stopped");
        m_parkingCompletedSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onParkingcompletedsubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initParkingcompletedsub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("ParkingCompletedSub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_parkingCompletedSubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_parkingCompletedSubConsumer.enableStateInSchedule();
        m_parkingCompletedSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_parkingCompletedSubConsumer.setPriority(comm::Priority::Medium);
        m_parkingCompletedSubConsumer.setWeight(1);
        m_parkingCompletedSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onParkingcompletedsubState, *this));
        m_parkingCompletedSubConsumer.registerHandler<ACRT::std_msgs::msg::Bool>(
            utils::FunctionBuilder(&Scenario_selectorBase::onParkingcompletedsubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void Scenario_selectorBase::onGoal1subState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_goal1SubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onGoal1subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initGoal1sub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("Goal1Sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_goal1SubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal1SubConsumer.enableStateInSchedule();
        m_goal1SubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_goal1SubConsumer.setPriority(comm::Priority::Medium);
        m_goal1SubConsumer.setWeight(1);
        m_goal1SubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onGoal1subState, *this));
        m_goal1SubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Scenario_selectorBase::onGoal1subEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onGoal2subState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::geometry_msgs::msg::PoseStamped consumer due service stopped");
        m_goal2SubConsumer.start();
    }
}


//It will be called when the message of the service is received
void Scenario_selectorBase::onGoal2subEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped*)
{
    // Sub Class Scenario_selector should override it by need
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initGoal2sub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("Goal2Sub",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_goal2SubConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goal2SubConsumer.enableStateInSchedule();
        m_goal2SubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_goal2SubConsumer.setPriority(comm::Priority::Medium);
        m_goal2SubConsumer.setWeight(1);
        m_goal2SubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onGoal2subState, *this));
        m_goal2SubConsumer.registerHandler<ACRT::geometry_msgs::msg::PoseStamped>(
            utils::FunctionBuilder(&Scenario_selectorBase::onGoal2subEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onIsinlanepubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::std_msgs::msg::Bool is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initIsinlanepub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("IsInLanePub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_isInLanePubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_isInLanePubProvider.enableStateInSchedule();
        m_isInLanePubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_isInLanePubProvider.setPriority(comm::Priority::Medium);
        m_isInLanePubProvider.setWeight(1);
        m_isInLanePubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onIsinlanepubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onGoalpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initGoalpub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("GoalPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_goalPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_goalPubProvider.enableStateInSchedule();
        m_goalPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_goalPubProvider.setPriority(comm::Priority::Medium);
        m_goalPubProvider.setWeight(1);
        m_goalPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onGoalpubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Scenario_selectorBase::onPoseinmappubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::kq_msgs::msg::PoseInMap is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Scenario_selectorBase::initPoseinmappub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("PoseInMapPub",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_poseInMapPubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseInMapPubProvider.enableStateInSchedule();
        m_poseInMapPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_poseInMapPubProvider.setPriority(comm::Priority::Medium);
        m_poseInMapPubProvider.setWeight(1);
        m_poseInMapPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Scenario_selectorBase::onPoseinmappubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}





}
}