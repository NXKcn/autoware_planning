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

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/exec/Module.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "acfw/rte/comm/Cm.h"

// #include "tier4_rtc_msgs/msg/command.h"
// #include "tier4_rtc_msgs/msg/cooperate_command.h"
// #include "tier4_rtc_msgs/msg/cooperate_response.h"
// #include "tier4_rtc_msgs/msg/cooperate_status.h"
// #include "tier4_rtc_msgs/msg/module.h"

#include "tier4_rtc_msgs.h"
#include "tier4_rtc_msgs_ros2_event.h"
#include "tier4_rtc_msgs_ros2_method.h"
// #include <unique_identifier_msgs/msg/uuid.h>
#include "builtin_interfaces.h"

#include <mutex>
#include <string>
#include <vector>
#include <iostream>

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_RTCINTERFACE() \
    void onCooperatestatuspubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initCooperatestatuspub(const std::string & name) override; \
    void onAutomodeserviceState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodAutomodeservice(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param) override; \
    bool initAutomodeservice(const std::string & name) override; \
    void onCooperatecommandsserviceState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodCooperatecommandsservice(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::CooperateCommandsParams* param) override; \
    bool initCooperatecommandsservice(const std::string & name) override;


namespace planning
{
namespace rtc_interface
{
class RTCInterfaceBase : public exec::Module
{
public:
    using Module::Module;

    RTCInterfaceBase(exec::Runnable& r, const std::string & name, int domain_id = 0);
    ~RTCInterfaceBase() noexcept = default;

public:
    virtual bool startup();

protected:
    std::string name_;
    int domain_id_;

    virtual void onCooperatestatuspubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initCooperatestatuspub(const std::string & name);
    virtual void onAutomodeserviceState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodAutomodeservice(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param);
    virtual bool initAutomodeservice(const std::string & name);
    virtual void onCooperatecommandsserviceState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodCooperatecommandsservice(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::CooperateCommandsParams* param);
    virtual bool initCooperatecommandsservice(const std::string & name);

protected:
comm::SOAService<ACRT::tier4_rtc_msgs::msg::CooperateStatusArrayProvider> m_cooperateStatusPubProvider;
comm::SOAService<ACRT::tier4_rtc_msgs::srv::AutoModeCallee> m_autoModeServiceCallee;
comm::SOAService<ACRT::tier4_rtc_msgs::srv::CooperateCommandsCallee> m_cooperateCommandsServiceCallee;
};


}
}