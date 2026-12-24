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
#include "acfw/rte/comm/Cm.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "tier4_rtc_msgs_ros2_method.h"

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_RTCAUTOMODEMANAGERINTERFACE() \
    void onEnableCliState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodEnableCliReply(const core::ContextInfo& ctx, acfw::cm::Result result, const ACRT::tier4_rtc_msgs::srv::AutoModeReturn* reply) override; \
    bool initEnableCli() override; \
    void onEnableSrvState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onCallMethodEnableSrv(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param) override; \
    bool initEnableSrv() override;


namespace wch_design
{
namespace planning
{

class RTCAutoModeManagerInterfaceBase : public exec::Module
{
public:
    using Module::Module;

    RTCAutoModeManagerInterfaceBase(exec::Runnable& runnable, const std::string& module_name, const bool& default_enable);

    ~RTCAutoModeManagerInterfaceBase() noexcept = default;

public:
    virtual bool startup();

protected:
    virtual void onEnableCliState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodEnableCliReply(const core::ContextInfo& ctx, acfw::cm::Result result, const ACRT::tier4_rtc_msgs::srv::AutoModeReturn* reply);
    virtual bool initEnableCli();
    virtual void onEnableSrvState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onCallMethodEnableSrv(const core::ContextInfo& ctx, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param);
    virtual bool initEnableSrv();

protected:
    comm::SOAService<ACRT::tier4_rtc_msgs::srv::AutoModeCaller> m_enable_cliCaller;
    comm::SOAService<ACRT::tier4_rtc_msgs::srv::AutoModeCallee> m_enable_srvCallee;

protected:
    std::string module_name_;
    bool default_enable_;
};


}
}