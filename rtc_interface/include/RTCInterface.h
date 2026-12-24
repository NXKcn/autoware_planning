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

#pragma once

#include "RTCInterfaceBase.h"

#include "builtin_interfaces.h"

using namespace acfw::rte;


namespace planning
{
namespace rtc_interface
{
using AC_ROS::tier4_rtc_msgs::msg::Command;
using AC_ROS::tier4_rtc_msgs::msg::CooperateCommand;
using AC_ROS::tier4_rtc_msgs::msg::CooperateResponse;
using AC_ROS::tier4_rtc_msgs::msg::CooperateStatus;
using ACRT::tier4_rtc_msgs::msg::CooperateStatusArray;
using AC_ROS::unique_identifier_msgs::msg::UUID;
using AC_ROS::builtin_interfaces::msg::Time;

using RTC_Module = AC_ROS::tier4_rtc_msgs::msg::Module;

class RTCInterface : public RTCInterfaceBase
{
public:
    using RTCInterfaceBase::RTCInterfaceBase;

    RTCInterface(exec::Runnable& r, const std::string & name, int domain_id = 0);
    ~RTCInterface() noexcept = default;

public:
    bool startup() override;

    void publishCooperateStatus(const Time & stamp);
    void updateCooperateStatus(const UUID & uuid, const bool safe, const double start_distance, 
        const double finish_distance,const Time & stamp);
    void removeCooperateStatus(const UUID & uuid);
    void clearCooperateStatus();
    bool isActivated(const UUID & uuid);
    bool isRegistered(const UUID & uuid);
    void lockCommandUpdate();
    void unlockCommandUpdate();

private:
    // Do not change the macro! It's the soa callbacks declare.
    std::vector<CooperateResponse> validateCooperateCommands(
        const std::vector<CooperateCommand> & commands);
    void updateCooperateCommandStatus(const std::vector<CooperateCommand> & commands);
    void removeStoredCommand(const UUID & uuid);
    bool isLocked() const;

    std::mutex mutex_;
    RTC_Module module_;
    CooperateStatusArray registered_status_;
    std::vector<CooperateCommand> stored_commands_;
    bool is_auto_mode_;
    bool is_locked_;
    SOA_CALLBACK_DECLARE_FOR_RTCINTERFACE()
};


}
}