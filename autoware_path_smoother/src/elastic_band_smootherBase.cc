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
#include "elastic_band_smootherBase.h"





namespace wch_design
{
namespace planning
{

// Service wrapper classes
Elastic_band_smootherBase::~Elastic_band_smootherBase() noexcept = default;
Elastic_band_smootherBase::Elastic_band_smootherBase(RunnableId runnableId, std::string runnableConfig)
  : Runnable(runnableId, runnableConfig)
{
}
//Initialize the runnable instance when it starts
bool Elastic_band_smootherBase::init() noexcept
{

    //Initialize the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (!initTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::PathProvider)
    if (!initPathPub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::PathProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::PathConsumer)
    if (!initPathSub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::PathConsumer");
        return false;
    }
    //Initialize the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (!initOdometrySub())
    {
        ErrorLog("failed to init ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Initialize the service(ACRT::tier4_debug_msgs::msg::StringStampedProvider)
    if (!initDebugCalculationTimeStrPub())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::StringStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_debug_msgs::msg::Float64StampedProvider)
    if (!initDebugCalculationTimeFloatPub())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::Float64StampedProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (!initDebugExtendedTrajPub())
    {
        ErrorLog("failed to init ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }

    //Start the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_traj_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::PathProvider)
    if (acfw::cm::Result::OK != m_path_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::PathProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::PathConsumer)
    if (acfw::cm::Result::OK != m_path_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::PathConsumer");
        return false;
    }
    //Start the service(ACRT::nav_msgs::msg::OdometryConsumer)
    if (acfw::cm::Result::OK != m_odometry_sub_Consumer.start())
    {
        ErrorLog("failed to start ACRT::nav_msgs::msg::OdometryConsumer");
        return false;
    }
    //Start the service(ACRT::tier4_debug_msgs::msg::StringStampedProvider)
    if (acfw::cm::Result::OK != m_debug_calculation_time_str_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::StringStampedProvider");
        return false;
    }
    //Start the service(ACRT::tier4_debug_msgs::msg::Float64StampedProvider)
    if (acfw::cm::Result::OK != m_debug_calculation_time_float_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::Float64StampedProvider");
        return false;
    }
    //Start the service(ACRT::autoware_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_debug_extended_traj_pub_Provider.start())
    {
        ErrorLog("failed to start ACRT::autoware_planning_msgs::msg::TrajectoryProvider");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("traj_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_traj_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_traj_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onPathPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initPathPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("path_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_path_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_path_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onPathPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onPathSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::autoware_planning_msgs::msg::Path is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::autoware_planning_msgs::msg::Path consumer due service stopped");
        m_path_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Elastic_band_smootherBase::onPathSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::Path*)
{
    // Sub Class Elastic_band_smoother should override it by need
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initPathSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("path_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_path_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_path_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onPathSubState, *this));
        m_path_sub_Consumer.registerHandler<ACRT::autoware_planning_msgs::msg::Path>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onPathSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onOdometrySubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::nav_msgs::msg::Odometry consumer due service stopped");
        m_odometry_sub_Consumer.start();
    }
}


//It will be called when the message of the service is received
void Elastic_band_smootherBase::onOdometrySubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry*)
{
    // Sub Class Elastic_band_smoother should override it by need
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initOdometrySub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("odometry_sub_",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_odometry_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_odometry_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onOdometrySubState, *this));
        m_odometry_sub_Consumer.registerHandler<ACRT::nav_msgs::msg::Odometry>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onOdometrySubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onDebugCalculationTimeStrPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_internal_debug_msgs::msg::StringStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initDebugCalculationTimeStrPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_calculation_time_str_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_calculation_time_str_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_calculation_time_str_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onDebugCalculationTimeStrPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onDebugCalculationTimeFloatPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_internal_debug_msgs::msg::Float64Stamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initDebugCalculationTimeFloatPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_calculation_time_float_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_calculation_time_float_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_calculation_time_float_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onDebugCalculationTimeFloatPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void Elastic_band_smootherBase::onDebugExtendedTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool Elastic_band_smootherBase::initDebugExtendedTrajPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("debug_extended_traj_pub_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_extended_traj_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_extended_traj_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&Elastic_band_smootherBase::onDebugExtendedTrajPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}