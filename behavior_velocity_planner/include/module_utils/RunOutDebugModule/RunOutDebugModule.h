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

#include "RunOutDebugModuleBase.h"

using namespace acfw::rte;


namespace wch_design
{
namespace planning
{

class RunOutDebugModule : public RunOutDebugModuleBase
{
public:
    using RunOutDebugModuleBase::RunOutDebugModuleBase;

    ~RunOutDebugModule() noexcept = default;

public:
    bool startup() override;
    void publishDebugValue(const AC_ROS::tier4_debug_msgs::msg::Float32MultiArrayStamped & debug_msg);
    void publishAccelReason(const AC_ROS::tier4_debug_msgs::msg::Int32Stamped & accel_reason);
    void publishDebugTrajectory(const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & trajectory);

private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_RUNOUTDEBUGMODULE()
};


}
}