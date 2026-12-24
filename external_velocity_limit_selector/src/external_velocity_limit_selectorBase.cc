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
#include "external_velocity_limit_selectorBase.h"

namespace wch_design
{
namespace planning
{

// Initialize the runnable instance when it starts
bool External_velocity_limit_selectorBase::init() noexcept
{

    // Initialize the
    // service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (!initPubExternalVelocityLimit())
    {
        ErrorLog(
            "failed to init "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    // Initialize the
    // service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (!initSubExternalVelocityLimitFromApi())
    {
        ErrorLog(
            "failed to init "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    // Initialize the
    // service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (!initSubExternalVelocityLimitFromInternal())
    {
        ErrorLog(
            "failed to init "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    // Initialize the
    // service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandConsumer)
    if (!initSubVelocityLimitClearCommand())
    {
        ErrorLog(
            "failed to init "
            "ACRT::tier4_planning_msgs::msg::"
            "VelocityLimitClearCommandConsumer");
        return false;
    }

    // Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (acfw::cm::Result::OK != m_pub_external_velocity_limit_Provider.start())
    {
        ErrorLog(
            "failed to start "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    // Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (acfw::cm::Result::OK
        != m_sub_external_velocity_limit_from_api_Consumer.start())
    {
        ErrorLog(
            "failed to start "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    // Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer)
    if (acfw::cm::Result::OK
        != m_sub_external_velocity_limit_from_internal_Consumer.start())
    {
        ErrorLog(
            "failed to start "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer");
        return false;
    }
    // Start the
    // service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandConsumer)
    if (acfw::cm::Result::OK
        != m_sub_velocity_limit_clear_command_Consumer.start())
    {
        ErrorLog(
            "failed to start "
            "ACRT::tier4_planning_msgs::msg::"
            "VelocityLimitClearCommandConsumer");
        return false;
    }

    return true;
}

// It will be called when the state of the service is changed
void External_velocity_limit_selectorBase::onPubExternalVelocityLimitState(
    const core::ContextInfo&,
    acfw::cm::Service::State state)
{
    InfoLog(
        "State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimit is "
        "called with state = %d.",
        static_cast<int>(state));
}

// It will be called when the body context is initialized
bool External_velocity_limit_selectorBase::initPubExternalVelocityLimit()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_external_velocity_limit_",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_external_velocity_limit_Provider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_external_velocity_limit_Provider.enableStateInSchedule();
        m_pub_external_velocity_limit_Provider.enablePolicy(
            comm::DispatchPolicy::Default);
        m_pub_external_velocity_limit_Provider.setPriority(
            comm::Priority::Medium);
        m_pub_external_velocity_limit_Provider.setWeight(1);
        m_pub_external_velocity_limit_Provider
            .registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&External_velocity_limit_selectorBase::
                                           onPubExternalVelocityLimitState,
                    *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

// It will be called when the state of the service is changed
void External_velocity_limit_selectorBase::
    onSubExternalVelocityLimitFromApiState(const core::ContextInfo&,
        acfw::cm::Service::State state)
{
    InfoLog(
        "State:EventConsumer ACRT::tier4_planning_msgs::msg::VelocityLimit is "
        "called with state = %d.",
        static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog(
            "re-start ACRT::tier4_planning_msgs::msg::VelocityLimit consumer "
            "due service stopped");
        m_sub_external_velocity_limit_from_api_Consumer.start();
    }
}

// It will be called when the message of the service is received
void External_velocity_limit_selectorBase::
    onSubExternalVelocityLimitFromApiEvent(const core::ContextInfo&,
        const ACRT::tier4_planning_msgs::msg::VelocityLimit*)
{
    // Sub Class External_velocity_limit_selector should override it by need
}

// It will be called when the body context is initialized
bool External_velocity_limit_selectorBase::initSubExternalVelocityLimitFromApi()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec         = configModule->getServiceSpecification(
        "sub_external_velocity_limit_from_api_",
        module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res
        = m_sub_external_velocity_limit_from_api_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_external_velocity_limit_from_api_Consumer.enableStateInSchedule();
        m_sub_external_velocity_limit_from_api_Consumer.enablePolicy(
            comm::DispatchPolicy::Default);
        m_sub_external_velocity_limit_from_api_Consumer.setPriority(
            comm::Priority::Medium);
        m_sub_external_velocity_limit_from_api_Consumer.setWeight(1);
        m_sub_external_velocity_limit_from_api_Consumer
            .registerHandler<acfw::cm::Service::State>(utils::FunctionBuilder(
                &External_velocity_limit_selectorBase::
                    onSubExternalVelocityLimitFromApiState,
                *this));
        m_sub_external_velocity_limit_from_api_Consumer
            .registerHandler<ACRT::tier4_planning_msgs::msg::VelocityLimit>(
                utils::FunctionBuilder(
                    &External_velocity_limit_selectorBase::
                        onSubExternalVelocityLimitFromApiEvent,
                    *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

// It will be called when the state of the service is changed
void External_velocity_limit_selectorBase::
    onSubExternalVelocityLimitFromInternalState(const core::ContextInfo&,
        acfw::cm::Service::State state)
{
    InfoLog(
        "State:EventConsumer ACRT::tier4_planning_msgs::msg::VelocityLimit is "
        "called with state = %d.",
        static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog(
            "re-start ACRT::tier4_planning_msgs::msg::VelocityLimit consumer "
            "due service stopped");
        m_sub_external_velocity_limit_from_internal_Consumer.start();
    }
}

// It will be called when the message of the service is received
void External_velocity_limit_selectorBase::
    onSubExternalVelocityLimitFromInternalEvent(const core::ContextInfo&,
        const ACRT::tier4_planning_msgs::msg::VelocityLimit*)
{
    // Sub Class External_velocity_limit_selector should override it by need
}

// It will be called when the body context is initialized
bool External_velocity_limit_selectorBase::
    initSubExternalVelocityLimitFromInternal()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec         = configModule->getServiceSpecification(
        "sub_external_velocity_limit_from_internal_",
        module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_external_velocity_limit_from_internal_Consumer.create(
        spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_external_velocity_limit_from_internal_Consumer
            .enableStateInSchedule();
        m_sub_external_velocity_limit_from_internal_Consumer.enablePolicy(
            comm::DispatchPolicy::Default);
        m_sub_external_velocity_limit_from_internal_Consumer.setPriority(
            comm::Priority::Medium);
        m_sub_external_velocity_limit_from_internal_Consumer.setWeight(1);
        m_sub_external_velocity_limit_from_internal_Consumer
            .registerHandler<acfw::cm::Service::State>(utils::FunctionBuilder(
                &External_velocity_limit_selectorBase::
                    onSubExternalVelocityLimitFromInternalState,
                *this));
        m_sub_external_velocity_limit_from_internal_Consumer
            .registerHandler<ACRT::tier4_planning_msgs::msg::VelocityLimit>(
                utils::FunctionBuilder(
                    &External_velocity_limit_selectorBase::
                        onSubExternalVelocityLimitFromInternalEvent,
                    *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

// It will be called when the state of the service is changed
void External_velocity_limit_selectorBase::onSubVelocityLimitClearCommandState(
    const core::ContextInfo&,
    acfw::cm::Service::State state)
{
    InfoLog(
        "State:EventConsumer "
        "ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand is called "
        "with state = %d.",
        static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog(
            "re-start "
            "ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand "
            "consumer due service stopped");
        m_sub_velocity_limit_clear_command_Consumer.start();
    }
}

// It will be called when the message of the service is received
void External_velocity_limit_selectorBase::onSubVelocityLimitClearCommandEvent(
    const core::ContextInfo&,
    const ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand*)
{
    // Sub Class External_velocity_limit_selector should override it by need
}

// It will be called when the body context is initialized
bool External_velocity_limit_selectorBase::initSubVelocityLimitClearCommand()
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto spec         = configModule->getServiceSpecification(
        "sub_velocity_limit_clear_command_",
        module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_velocity_limit_clear_command_Consumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_velocity_limit_clear_command_Consumer.enableStateInSchedule();
        m_sub_velocity_limit_clear_command_Consumer.enablePolicy(
            comm::DispatchPolicy::Default);
        m_sub_velocity_limit_clear_command_Consumer.setPriority(
            comm::Priority::Medium);
        m_sub_velocity_limit_clear_command_Consumer.setWeight(1);
        m_sub_velocity_limit_clear_command_Consumer
            .registerHandler<acfw::cm::Service::State>(
                utils::FunctionBuilder(&External_velocity_limit_selectorBase::
                                           onSubVelocityLimitClearCommandState,
                    *this));
        m_sub_velocity_limit_clear_command_Consumer.registerHandler<
            ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand>(
            utils::FunctionBuilder(&External_velocity_limit_selectorBase::
                                       onSubVelocityLimitClearCommandEvent,
                *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

}  // namespace planning
}  // namespace wch_design
