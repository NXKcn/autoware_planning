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

#include "SceneInterfaceModuleBase.h"

using namespace acfw::rte;


namespace wch_design
{
namespace planning
{

class SceneInterfaceModule : public SceneInterfaceModuleBase
{
public:
    using SceneInterfaceModuleBase::SceneInterfaceModuleBase;
    SceneInterfaceModule(exec::Runnable& r,const std::string & module_name, int domain_id = 0)
    : SceneInterfaceModuleBase(r,module_name, domain_id)
    {
        std::cout << "module: " << module_name << " SceneInterfaceModule constructor" << std::endl;
    };
    ~SceneInterfaceModule() noexcept = default;

public:
    bool startup() override;
    void publishStopReason(const AC_ROS::tier4_planning_msgs::msg::StopReasonArray & stop_reason_array);
    void publishInfrastructureCommand(const AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommandArray & infrastructure_command_array);
    void publishDebugMarkerArray(const AC_ROS::visualization_msgs::msg::MarkerArray & debug_marker_array);
    void publishDebugPath(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & debug_path);
    void publishVirtualWallMarkerArray(const AC_ROS::visualization_msgs::msg::MarkerArray & virtual_wall_marker_array);
    void publishProcessingTime(const AC_ROS::tier4_debug_msgs::msg::Float64Stamped & processing_time);
    void publishVelLimit(ACRT::tier4_planning_msgs::msg::VelocityLimit & velocity_limit);
    void publishClearVelLimit(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand & velocity_limit_clear_command);
private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_SCENEINTERFACEMODULE()
};


}
}