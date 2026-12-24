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

#ifndef RTC_AUTO_MODE_MANAGER__RTC_AUTO_MODE_MANAGER_INTERFACE_HPP_
#define RTC_AUTO_MODE_MANAGER__RTC_AUTO_MODE_MANAGER_INTERFACE_HPP_

#pragma once

#include "RTCAutoModeManagerInterfaceBase.h"

// #include "tier4_rtc_msgs/srv/auto_mode.hpp"

#include <memory>
#include <string>
#include <vector>
#include <iostream>
using namespace acfw::rte;


namespace wch_design
{
namespace planning
{
// using ACRT::tier4_rtc_msgs::srv::AutoMode;

class RTCAutoModeManagerInterface : public RTCAutoModeManagerInterfaceBase
{
public:
    // using RTCAutoModeManagerInterfaceBase::RTCAutoModeManagerInterfaceBase;

    RTCAutoModeManagerInterface(exec::Runnable& runnable, const std::string& module_name, const bool& default_enable);

    ~RTCAutoModeManagerInterface() noexcept = default;

public:
    bool startup() override;
    
private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_RTCAUTOMODEMANAGERINTERFACE()
};


}
}

#endif  // RTC_AUTO_MODE_MANAGER__RTC_AUTO_MODE_MANAGER_INTERFACE_HPP_