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
#include "visualization_msgs_ros2_event.h"
#include "autoware_auto_planning_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "tier4_v2x_msgs_ros2_event.h"
#include "tier4_debug_msgs_ros2_event.h"
#include <iostream>

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_SCENEINTERFACEMODULE() \
    void onPubDebugState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubDebug() override; \
    void onPubDebugPathState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubDebugPath() override; \
    void onPubVirtualWallState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubVirtualWall() override; \
    void onPubStopReasonState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubStopReason() override; \
    void onPubInfrastructureCommandsState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubInfrastructureCommands() override; \
    void onProcessingTimePublisherState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initProcessingTimePublisher() override; \
    void onPubVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubVelLimit() override; \
    void onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initPubClearVelLimit() override; 


namespace wch_design
{
namespace planning
{

class SceneInterfaceModuleBase : public exec::Module
{
public:
    using Module::Module;
    SceneInterfaceModuleBase(exec::Runnable& r,const std::string & module_name, int domain_id = 0)
    : Module(r),module_name_(module_name), domain_id_(domain_id)
    {
        std::cout << "module: " << module_name << " SceneInterfaceModuleBase constructor" << std::endl;
    };
    ~SceneInterfaceModuleBase() noexcept = default;

public:
    virtual bool startup();

protected:
    virtual void onPubDebugState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubDebug();
    virtual void onPubDebugPathState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubDebugPath();
    virtual void onPubVirtualWallState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubVirtualWall();
    virtual void onPubStopReasonState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubStopReason();
    virtual void onPubInfrastructureCommandsState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubInfrastructureCommands();
    virtual void onProcessingTimePublisherState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initProcessingTimePublisher();
    virtual void onPubVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubVelLimit();
    virtual void onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initPubClearVelLimit();

protected:
    comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_pub_debugProvider;
    comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdProvider> m_pub_debug_pathProvider;
    comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_pub_virtual_wallProvider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::StopReasonArrayProvider> m_pub_stop_reasonProvider;
    comm::SOAService<ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayProvider> m_pub_infrastructure_commandsProvider;
    comm::SOAService<ACRT::tier4_debug_msgs::msg::Float64StampedProvider> m_processing_time_publisherProvider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider> m_pub_vel_limitProvider;
    comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider> m_pub_clear_vel_limitProvider;

protected:
    std::string module_name_;
    int domain_id_;
};


}
}