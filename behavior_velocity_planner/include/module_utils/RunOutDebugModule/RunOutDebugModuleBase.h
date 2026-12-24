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
#include "acfw/rte/exec/Module.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "tier4_debug_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_RUNOUTDEBUGMODULE() \
    void onPubDebugValuesState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubDebugValues() override; \
    void onPubAccelReasonState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubAccelReason() override; \
    void onPubDebugTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubDebugTrajectory() override;


namespace wch_design
{
namespace planning
{

class RunOutDebugModuleBase : public exec::Module
{
public:
    using Module::Module;

    ~RunOutDebugModuleBase() noexcept = default;

public:
    virtual bool startup();

protected:
    virtual void onPubDebugValuesState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubDebugValues();
    virtual void onPubAccelReasonState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubAccelReason();
    virtual void onPubDebugTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubDebugTrajectory();

protected:
    comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32MultiArrayStampedProvider> m_pub_debug_valuesProvider;
    comm::SOAService<ACRT::tier4_debug_msgs::msg::Int32StampedProvider> m_pub_accel_reasonProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider> m_pub_debug_trajectoryProvider;
};


}
}