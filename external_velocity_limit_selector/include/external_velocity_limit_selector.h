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

#include "external_velocity_limit_selectorBase.h"
#include <iostream>
#include "cs/CSClient.h"
#include "cs/CSTypes.h"

using namespace acfw::rte;

namespace wch_design
{
namespace planning
{

using AC_ROS::tier4_planning_msgs::msg::VelocityLimit;
using AC_ROS::tier4_planning_msgs::msg::VelocityLimitClearCommand;
using AC_ROS::tier4_planning_msgs::msg::VelocityLimitConstraints;

class External_velocity_limit_selector
    : public External_velocity_limit_selectorBase
{
public:
    static constexpr const char* CS_LOADER_SPACE
        = "planning__external_velocity_limit_selector";

    External_velocity_limit_selector(
        acfw::rte::exec::Runnable::RunnableId runnableId,
        std::string runnableConfig);

    ~External_velocity_limit_selector() noexcept = default;

    bool init() noexcept override;

    struct NodeParam
    {
        double max_velocity;
        // constraints for normal driving
        double normal_min_acc;
        double normal_max_acc;
        double normal_min_jerk;
        double normal_max_jerk;
        // constraints to be observed
        double limit_min_acc;
        double limit_max_acc;
        double limit_min_jerk;
        double limit_max_jerk;
    };

private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_EXTERNAL_VELOCITY_LIMIT_SELECTOR()

    ACRT::tier4_planning_msgs::msg::VelocityLimit msg_to_event(
        const VelocityLimit& velocity_limit);
    VelocityLimit event_to_msg(
        const ACRT::tier4_planning_msgs::msg::VelocityLimit& event);
    VelocityLimitClearCommand event_to_msg(
        const ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand& event);
    void publishVelocityLimit(const VelocityLimit& velocity_limit);
    void setVelocityLimitFromAPI(const VelocityLimit& velocity_limit);
    void setVelocityLimitFromInternal(const VelocityLimit& velocity_limit);
    void clearVelocityLimit(const std::string& sender);
    void updateVelocityLimit();
    VelocityLimit getCurrentVelocityLimit()
    {
        return hardest_limit_;
    }

    // Parameters
    NodeParam node_param_{};
    VelocityLimit hardest_limit_{};
    std::unordered_map<std::string, VelocityLimit> velocity_limit_table_;

    double max_velocity_ = 0.0;
    double normal_min_acc_ = 0.0;
    double normal_max_acc_ = 0.0;
    double normal_min_jerk_ = 0.0;
    double normal_max_jerk_ = 0.0;
    double limit_min_acc_ = 0.0;
    double limit_max_acc_ = 0.0;
    double limit_min_jerk_ = 0.0;
    double limit_max_jerk_ = 0.0;
};

}  // namespace planning
}  // namespace wch_design
