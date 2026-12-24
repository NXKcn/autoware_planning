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
#include "planning_error_monitorBase.h"

namespace wch_design
{
namespace planning_diagnostics
{

// Initialize the runnable instance when it starts
bool Planning_error_monitorBase::init() noexcept
{

    // Initialize the
    // service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (!initTrajSub())
    {
        ErrorLog(
            "failed to init "
            "ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    // Initialize the
    // service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initDebugVizPub())
    {
        ErrorLog(
            "failed to init "
            "ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }

    // Start the
    // service(ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer)
    if (acfw::cm::Result::OK != m_traj_sub_Consumer.start())
    {
        ErrorLog(
            "failed to start "
            "ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer");
        return false;
    }
    // Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_debug_viz_pub_Provider.start())
    {
        ErrorLog(
            "failed to start "
            "ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }

    return true;
}

// It will be called when the state of the service is changed
void Planning_error_monitorBase::onTrajSubState(const core::ContextInfo&,
    acfw::cm::Service::State state)
{
    InfoLog(
        "State:EventConsumer "
        "ACRT::autoware_auto_planning_msgs::msg::Trajectory is called with "
        "state = %d.",
        static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog(
            "re-start ACRT::autoware_auto_planning_msgs::msg::Trajectory "
            "consumer due service stopped");
        m_traj_sub_Consumer.start();
    }
}

// It will be called when the message of the service is received
void Planning_error_monitorBase::onTrajSubEvent(const core::ContextInfo&,
    const ACRT::autoware_auto_planning_msgs::msg::Trajectory*)
{
    // Sub Class Planning_error_monitor should override it by need
}

// It will be called when the body context is initialized
bool Planning_error_monitorBase::initTrajSub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec         = configModule->getServiceSpecification(
        "traj_sub_", module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_traj_sub_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_traj_sub_Consumer.enableStateInSchedule();
        m_traj_sub_Consumer.enablePolicy(comm::DispatchPolicy::Default);
        m_traj_sub_Consumer.setPriority(comm::Priority::Medium);
        m_traj_sub_Consumer.setWeight(1);
        m_traj_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(
                &Planning_error_monitorBase::onTrajSubState, *this));
        m_traj_sub_Consumer.registerHandler<
            ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(
                &Planning_error_monitorBase::onTrajSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

// It will be called when the state of the service is changed
void Planning_error_monitorBase::onDebugVizPubState(const core::ContextInfo&,
    acfw::cm::Service::State state)
{
    InfoLog(
        "State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is "
        "called with state = %d.",
        static_cast<int>(state));
}

// It will be called when the body context is initialized
bool Planning_error_monitorBase::initDebugVizPub()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec         = configModule->getServiceSpecification(
        "debug_viz_pub_", module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_debug_viz_pub_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_debug_viz_pub_Provider.enableStateInSchedule();
        m_debug_viz_pub_Provider.enablePolicy(comm::DispatchPolicy::Default);
        m_debug_viz_pub_Provider.setPriority(comm::Priority::Medium);
        m_debug_viz_pub_Provider.setWeight(1);
        m_debug_viz_pub_Provider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(
                &Planning_error_monitorBase::onDebugVizPubState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

}  // namespace planning_diagnostics
}  // namespace wch_design
