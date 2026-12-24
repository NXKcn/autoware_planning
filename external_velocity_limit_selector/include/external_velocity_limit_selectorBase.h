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

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_EXTERNAL_VELOCITY_LIMIT_SELECTOR()           \
    void onPubExternalVelocityLimitState(const core::ContextInfo& ctx,        \
        acfw::cm::Service::State state) override;                             \
    bool initPubExternalVelocityLimit() override;                             \
    void onSubExternalVelocityLimitFromApiState(const core::ContextInfo& ctx, \
        acfw::cm::Service::State state) override;                             \
    void onSubExternalVelocityLimitFromApiEvent(const core::ContextInfo& ctx, \
        const ACRT::tier4_planning_msgs::msg::VelocityLimit* event) override; \
    bool initSubExternalVelocityLimitFromApi() override;                      \
    void onSubExternalVelocityLimitFromInternalState(                         \
        const core::ContextInfo& ctx, acfw::cm::Service::State state)         \
        override;                                                             \
    void onSubExternalVelocityLimitFromInternalEvent(                         \
        const core::ContextInfo& ctx,                                         \
        const ACRT::tier4_planning_msgs::msg::VelocityLimit* event) override; \
    bool initSubExternalVelocityLimitFromInternal() override;                 \
    void onSubVelocityLimitClearCommandState(const core::ContextInfo& ctx,    \
        acfw::cm::Service::State state) override;                             \
    void onSubVelocityLimitClearCommandEvent(const core::ContextInfo& ctx,    \
        const ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand*      \
            event) override;                                                  \
    bool initSubVelocityLimitClearCommand() override;

namespace wch_design
{
namespace planning
{

class External_velocity_limit_selectorBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~External_velocity_limit_selectorBase() noexcept = default;

    virtual bool init() noexcept override;

protected:
    virtual void onPubExternalVelocityLimitState(const core::ContextInfo& ctx,
        acfw::cm::Service::State state);
    virtual bool initPubExternalVelocityLimit();
    virtual void onSubExternalVelocityLimitFromApiState(
        const core::ContextInfo& ctx,
        acfw::cm::Service::State state);
    virtual void onSubExternalVelocityLimitFromApiEvent(
        const core::ContextInfo& ctx,
        const ACRT::tier4_planning_msgs::msg::VelocityLimit* event);
    virtual bool initSubExternalVelocityLimitFromApi();
    virtual void onSubExternalVelocityLimitFromInternalState(
        const core::ContextInfo& ctx,
        acfw::cm::Service::State state);
    virtual void onSubExternalVelocityLimitFromInternalEvent(
        const core::ContextInfo& ctx,
        const ACRT::tier4_planning_msgs::msg::VelocityLimit* event);
    virtual bool initSubExternalVelocityLimitFromInternal();
    virtual void onSubVelocityLimitClearCommandState(
        const core::ContextInfo& ctx,
        acfw::cm::Service::State state);
    virtual void onSubVelocityLimitClearCommandEvent(
        const core::ContextInfo& ctx,
        const ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand* event);
    virtual bool initSubVelocityLimitClearCommand();

protected:
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider>
        m_pub_external_velocity_limit_Provider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer>
        m_sub_external_velocity_limit_from_api_Consumer;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer>
        m_sub_external_velocity_limit_from_internal_Consumer;
    comm::SOAService<
        ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandConsumer>
        m_sub_velocity_limit_clear_command_Consumer;
};

}  // namespace planning
}  // namespace wch_design
