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

#include "RTCAutoModeManagerNodeBase.h"
// #include "rtc_auto_mode_manager/rtc_auto_mode_manager_interface.h"

using namespace acfw::rte;


namespace wch_design
{
namespace planning
{

class RTCAutoModeManagerNode : public RTCAutoModeManagerNodeBase
{
public:
    using RTCAutoModeManagerNodeBase::RTCAutoModeManagerNodeBase;

    ~RTCAutoModeManagerNode() noexcept = default;

    bool init() noexcept override;

private:
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_RTCAUTOMODEMANAGERNODE()
};


}
}