// Copyright 2020 Tier IV, Inc. All rights reserved.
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

#ifndef GOAL_POSE_VISUALIZER__GOAL_POSE_VISUALIZER_HPP_
#define GOAL_POSE_VISUALIZER__GOAL_POSE_VISUALIZER_HPP_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/exec/Module.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "acfw/rte/comm/Cm.h"

#include "autoware_planning_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"

#include <iostream>

using namespace acfw::rte;

namespace planning
{
namespace mission_planner
{
class GoalPoseVisualizer : public exec::Module
{
public:
  GoalPoseVisualizer(exec::Runnable& r, int domain_id = 0) : Module(r), domain_id_(domain_id) {}

  bool startup(){
    // Process specs with domain_id
    const char* goal_pose_pub_spec_template = R"({
      "name": "GoalPosePub",
      "role": "server",
      "type": "geometry_msgs::msg::PoseStamped",
      "class": "event",
      "endpoints": [{
        "type": "dds",
        "config": {
          "topic": "rt/planning/mission_planning/echo_back_goal_pose",
          "domain": 0
        }
      }],
      "heartbeat_interval": 1000,
      "heartbeat_timeout": 3000,
      "meta": "{\"endpoint_auto_select\":false}"
    })";

    const char* route_sub_spec_template = R"({
      "class": "event",
      "role": "client",
      "type": "autoware_planning_msgs::msg::LaneletRoute",
      "name": "LaneletRouteSub",
      "endpoints": [{
        "type": "dds",
        "config": {
          "topic": "rt/planning/mission_planning/route",
          "domain": 0
        }
      }]
    })";

    goal_pose_pub_spec_ = processJsonSpec(goal_pose_pub_spec_template, "GoalPosePub");
    route_sub_spec_ = processJsonSpec(route_sub_spec_template, "RouteSub");

    if (!initGoalPosePub()){
        ErrorLog("failed to init initGoalPosePub");
        return false;
    }
    if (!initRouteSub()){
      ErrorLog("failed to init initRouteSub");
      return false;
    }
    return true;
  }
  void echo_back_route_callback(
    const ACRT::autoware_planning_msgs::msg::LaneletRoute& msg);

private:
  void onGoalPosePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  bool initGoalPosePub();

  void onRouteSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  void onRouteSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event);
  bool initRouteSub();

  /** \brief 通用 JSON spec 处理函数，替换 domain_id */
  std::string processJsonSpec(const char* spec_template, const char* spec_name);

  comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_poseStampedProvider;
  comm::SOAService<ACRT::autoware_planning_msgs::msg::LaneletRouteConsumer> m_laneletRouteConsumerConsumer;

  // domain ID and processed specs
  int domain_id_;
  std::string goal_pose_pub_spec_;
  std::string route_sub_spec_;
};

}
}  // namespace mission_planner
#endif  // GOAL_POSE_VISUALIZER__GOAL_POSE_VISUALIZER_HPP_
