// Copyright 2022 Tier IV, Inc.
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

#include "behavior_path_planner/steering_factor_interface.h"
#include "RTCInterface.h"
#include "acfw/rte/utils/Json.h"

namespace steering_factor_interface
{
SteeringFactorInterface::SteeringFactorInterface(
  exec::Runnable& r, const std::string & name, int domain_id )
  : Module(r), name_{name}, domain_id_{domain_id}
{
  // std::cout << " Constructor::SteeringFactorInterface():name = " << name << std::endl;
}

void SteeringFactorInterface::publishSteeringFactor(const Time & stamp)
{
  std::lock_guard<std::mutex> lock(mutex_);
  registered_steering_factors_.header.stamp = stamp;
  m_steeringFactorArrayPubProvider.sendEvent(&registered_steering_factors_);
}

void SteeringFactorInterface::updateSteeringFactor(
  const std::array<Pose, 2> & pose, const std::array<double, 2> distance, const uint16_t type,
  const uint16_t direction, const uint16_t status, const std::string detail)
{
  std::lock_guard<std::mutex> lock(mutex_);
  SteeringFactor factor;
  for (int i = 0; i < 2; ++i) factor.pose[i] = pose[i];
  for (int i = 0; i < 2; ++i) factor.distance[i] = (static_cast<float>(distance[i]));
  factor.type = type;
  factor.direction = direction;
  factor.status = status;
  factor.detail = detail;
  registered_steering_factors_.factors = {factor};
}

void SteeringFactorInterface::clearSteeringFactors()
{
  std::lock_guard<std::mutex> lock(mutex_);
  registered_steering_factors_.factors.clear();
}

/** \brief 处理 steering factor JSON spec，替换 domain_id */
void SteeringFactorInterface::processSteeringFactorJsonSpec() {
  using namespace acfw::rte;

  // 根据 name_ 确定 topic
  std::string topic;
  if (name_ == "intersection") {
    topic = "rt/planning/steering_factor/intersection";
  } else if (name_ == "pull_out") {
    topic = "rt/planning/steering_factor/pull_out";
  } else if (name_ == "avoidance") {
    topic = "rt/planning/steering_factor/avoidance";
  } else if (name_ == "lane_change") {
    topic = "rt/planning/steering_factor/lane_change";
  } else if (name_ == "pull_over") {
    topic = "rt/planning/steering_factor/pull_over";
  } else {
    ErrorLog("Unknown steering factor name: %s", name_.c_str());
    return;
  }

  // Spec 模板
  const char* spec_template = R"({
    "name": "SteeringFactorArrayPub",
    "role": "server",
    "type": "autoware_adapi_v1_msgs::msg::SteeringFactorArray",
    "class": "event",
    "endpoints": [{
      "type": "dds",
      "config": {
        "topic": "",
        "domain": 0
      }
    }],
    "heartbeat_interval": 1000,
    "heartbeat_timeout": 3000,
    "meta": "{\"endpoint_auto_select\":false}"
  })";

  std::string err;
  auto original = utils::Json::parse(spec_template, err);
  if (!err.empty()) {
    ErrorLog("Failed to parse JSON spec: %s", err.c_str());
    return;
  }

  auto root = original.objectItems();
  auto endpoints = root["endpoints"].arrayItems();

  if (!endpoints.empty()) {
    utils::Json::Array newEndpoints;
    for (auto& endpoint : endpoints) {
      utils::Json::Object newEndpoint;
      newEndpoint["type"] = endpoint["type"];
      utils::Json::Object newEndpoint_config;

      newEndpoint_config["topic"] = topic;
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  spec_ = utils::Json(root).dump();
  InfoLog("Steering factor spec: %s", spec_.c_str());
}

bool SteeringFactorInterface::initSteeringFactorArraypub()
{
    InfoLog("provider spec is %s.", spec_.c_str());
    auto res = m_steeringFactorArrayPubProvider.create(spec_.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_steeringFactorArrayPubProvider.enableStateInSchedule();
        m_steeringFactorArrayPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_steeringFactorArrayPubProvider.setPriority(comm::Priority::Medium);
        m_steeringFactorArrayPubProvider.setWeight(1);
        m_steeringFactorArrayPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SteeringFactorInterface::onSteeringFactorArraypubState, *this));
        res = m_steeringFactorArrayPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

void SteeringFactorInterface::onSteeringFactorArraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_adapi_v1_msgs::msg::SteeringFactorArray is called with state = %d.", static_cast<int>(state));
}

}  // namespace steering_factor_interface
