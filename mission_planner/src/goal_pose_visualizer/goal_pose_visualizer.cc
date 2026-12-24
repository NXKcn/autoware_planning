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

#include "goal_pose_visualizer.h"
#include "acfw/rte/utils/Json.h"

namespace planning
{
namespace mission_planner
{

/** \brief 通用 JSON spec 处理函数，替换 domain_id */
std::string GoalPoseVisualizer::processJsonSpec(const char* spec_template, const char* spec_name) {
  using namespace acfw::rte;

  std::string err;
  auto original = utils::Json::parse(spec_template, err);
  if (!err.empty()) {
    ErrorLog("Failed to parse %s JSON spec: %s", spec_name, err.c_str());
    return "";
  }

  auto root = original.objectItems();
  auto endpoints = root["endpoints"].arrayItems();

  if (!endpoints.empty()) {
    utils::Json::Array newEndpoints;
    for (auto& endpoint : endpoints) {
      utils::Json::Object newEndpoint;
      newEndpoint["type"] = endpoint["type"];
      utils::Json::Object newEndpoint_config;

      auto original_config = endpoint["config"].objectItems();
      newEndpoint_config["topic"] = original_config["topic"];
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  std::string result = utils::Json(root).dump();
  InfoLog("%s spec: %s", spec_name, result.c_str());
  return result;
}

void GoalPoseVisualizer::echo_back_route_callback(const ACRT::autoware_planning_msgs::msg::LaneletRoute& msg)
{
  ACRT::geometry_msgs::msg::PoseStamped goal_pose;
  goal_pose.header = msg.header;
  goal_pose.pose = msg.goal_pose;
  m_poseStampedProvider.sendEvent(&goal_pose);
}

//It will be called when the body context is initialized
bool GoalPoseVisualizer::initGoalPosePub()
{
    InfoLog("provider spec is %s.", goal_pose_pub_spec_.c_str());
    auto res = m_poseStampedProvider.create(goal_pose_pub_spec_.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_poseStampedProvider.enableStateInSchedule();
        m_poseStampedProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_poseStampedProvider.setPriority(comm::Priority::Medium);
        m_poseStampedProvider.setWeight(1);
        m_poseStampedProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&GoalPoseVisualizer::onGoalPosePubState, *this));
        res = m_poseStampedProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}
//It will be called when the state of the service is changed
void GoalPoseVisualizer::onGoalPosePubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider geometry_msgs::msg::PoseStamped is called with state = %d.", static_cast<int>(state));
}

//It will be called when the state of the service is changed
void GoalPoseVisualizer::onRouteSubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer autoware_planning_msgs::msg::LaneletRoute is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start autoware_planning_msgs::msg::LaneletRoute consumer due service stopped");
        m_laneletRouteConsumerConsumer.start();
    }
}
//It will be called when the message of the service is received
void GoalPoseVisualizer::onRouteSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event)
{
    // Add data type transformation in the future 
    echo_back_route_callback(*event);
}
//It will be called when the body context is initialized
bool GoalPoseVisualizer::initRouteSub()
{
    InfoLog("consumer spec is %s.", route_sub_spec_.c_str());
    auto res = m_laneletRouteConsumerConsumer.create(route_sub_spec_.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_laneletRouteConsumerConsumer.enableStateInSchedule();
        m_laneletRouteConsumerConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_laneletRouteConsumerConsumer.setPriority(comm::Priority::Medium);
        m_laneletRouteConsumerConsumer.setWeight(1);
        m_laneletRouteConsumerConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&GoalPoseVisualizer::onRouteSubState, *this));
        m_laneletRouteConsumerConsumer.registerHandler<ACRT::autoware_planning_msgs::msg::LaneletRoute>(
            utils::FunctionBuilder(&GoalPoseVisualizer::onRouteSubEvent, *this));
        res = m_laneletRouteConsumerConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

}
}  // namespace mission_planner

