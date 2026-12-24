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
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_PLANNING_ERROR_MONITOR()                \
    void onTrajSubState(const core::ContextInfo& ctx,                    \
        acfw::cm::Service::State state) override;                        \
    void onTrajSubEvent(const core::ContextInfo& ctx,                    \
        const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) \
        override;                                                        \
    bool initTrajSub() override;                                         \
    void onDebugVizPubState(const core::ContextInfo& ctx,                \
        acfw::cm::Service::State state) override;                        \
    bool initDebugVizPub() override;

namespace wch_design
{
namespace planning_diagnostics
{

class Planning_error_monitorBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~Planning_error_monitorBase() noexcept = default;

    virtual bool init() noexcept override;

protected:
    virtual void onTrajSubState(const core::ContextInfo& ctx,
        acfw::cm::Service::State state);
    virtual void onTrajSubEvent(const core::ContextInfo& ctx,
        const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
    virtual bool initTrajSub();
    virtual void onDebugVizPubState(const core::ContextInfo& ctx,
        acfw::cm::Service::State state);
    virtual bool initDebugVizPub();

protected:
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer>
        m_traj_sub_Consumer;
    comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider>
        m_debug_viz_pub_Provider;
};

}  // namespace planning_diagnostics
}  // namespace wch_design
