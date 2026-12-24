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

#include "TrafficLightStateModuleBase.h"

using namespace acfw::rte;


namespace wch_design
{
namespace planning
{

class TrafficLightStateModule : public TrafficLightStateModuleBase
{
public:
    using TrafficLightStateModuleBase::TrafficLightStateModuleBase;

    ~TrafficLightStateModule() noexcept = default;

public:
    bool startup() override;
    void publishTrafficLightState(const AC_ROS::autoware_auto_perception_msgs::msg::LookingTrafficSignal & tl_state);

private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_TRAFFICLIGHTSTATEMODULE()
};


}
}