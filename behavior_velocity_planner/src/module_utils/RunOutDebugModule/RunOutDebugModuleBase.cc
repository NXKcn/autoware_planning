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

#include "RunOutDebugModuleBase.h"


namespace wch_design
{
namespace planning
{

//Call it once when the runnable start this module
bool RunOutDebugModuleBase::startup()
{
    //Initialize the service(ACRT::tier4_debug_msgs::msg::Float32MultiArrayStampedProvider)
    if (!initPubDebugValues())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::Float32MultiArrayStampedProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_debug_msgs::msg::Int32StampedProvider)
    if (!initPubAccelReason())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::Int32StampedProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (!initPubDebugTrajectory())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }

    //Start the service(ACRT::tier4_debug_msgs::msg::Float32MultiArrayStampedProvider)
    if (acfw::cm::Result::OK != m_pub_debug_valuesProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::Float32MultiArrayStampedProvider");
        return false;
    }
    //Start the service(ACRT::tier4_debug_msgs::msg::Int32StampedProvider)
    if (acfw::cm::Result::OK != m_pub_accel_reasonProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::Int32StampedProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider)
    if (acfw::cm::Result::OK != m_pub_debug_trajectoryProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void RunOutDebugModuleBase::onPubDebugValuesState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool RunOutDebugModuleBase::initPubDebugValues()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_debug_values",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_debug_valuesProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_debug_valuesProvider.enableStateInSchedule();
        m_pub_debug_valuesProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_debug_valuesProvider.setPriority(comm::Priority::Medium);
        m_pub_debug_valuesProvider.setWeight(1);
        m_pub_debug_valuesProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RunOutDebugModuleBase::onPubDebugValuesState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void RunOutDebugModuleBase::onPubAccelReasonState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_debug_msgs::msg::Int32Stamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool RunOutDebugModuleBase::initPubAccelReason()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_accel_reason",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_accel_reasonProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_accel_reasonProvider.enableStateInSchedule();
        m_pub_accel_reasonProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_accel_reasonProvider.setPriority(comm::Priority::Medium);
        m_pub_accel_reasonProvider.setWeight(1);
        m_pub_accel_reasonProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RunOutDebugModuleBase::onPubAccelReasonState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void RunOutDebugModuleBase::onPubDebugTrajectoryState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool RunOutDebugModuleBase::initPubDebugTrajectory()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_debug_trajectory",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_debug_trajectoryProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_debug_trajectoryProvider.enableStateInSchedule();
        m_pub_debug_trajectoryProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_debug_trajectoryProvider.setPriority(comm::Priority::Medium);
        m_pub_debug_trajectoryProvider.setWeight(1);
        m_pub_debug_trajectoryProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RunOutDebugModuleBase::onPubDebugTrajectoryState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}