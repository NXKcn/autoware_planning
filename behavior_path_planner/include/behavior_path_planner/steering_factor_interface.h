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

#ifndef BEHAVIOR_PATH_PLANNER__STEERING_FACTOR_INTERFACE_HPP_
#define BEHAVIOR_PATH_PLANNER__STEERING_FACTOR_INTERFACE_HPP_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/exec/Module.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "acfw/rte/comm/Cm.h"

#include "autoware_adapi_v1_msgs.h"
#include "geometry_msgs.h"
#include "unique_identifier_msgs.h"
#include "builtin_interfaces.h"

#include "autoware_adapi_v1_msgs_ros2_event.h"


#include <mutex>
#include <string>
#include <vector>
#include <iostream>

using namespace acfw::rte;

namespace steering_factor_interface
{
using AC_ROS::autoware_adapi_v1_msgs::msg::SteeringFactor;
using ACRT::autoware_adapi_v1_msgs::msg::SteeringFactorArray;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::builtin_interfaces::msg::Time;

class SteeringFactorInterface : public exec::Module
{
public:
  SteeringFactorInterface(exec::Runnable& r, const std::string & name, int domain_id = 0);
  bool startup(){
    // Process steering factor spec with domain_id
    processSteeringFactorJsonSpec();

    if (!initSteeringFactorArraypub()){
        ErrorLog("failed to init initSteeringFactorArraypub");
        return false;
    }
    // std::cout << " SteeringFactorInterface::startup():name = " << name_ << std::endl;
    return true;
  }

  void publishSteeringFactor(const Time & stamp);
  void updateSteeringFactor(
    const std::array<Pose, 2> & pose, const std::array<double, 2> distance, const uint16_t type,
    const uint16_t direction, const uint16_t status, const std::string detail);
  void clearSteeringFactors();

private:
  std::string name_ = "factor";
  void onSteeringFactorArraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  bool initSteeringFactorArraypub();

  /** \brief 处理 steering factor JSON spec，替换 domain_id */
  void processSteeringFactorJsonSpec();

  comm::SOAService<ACRT::autoware_adapi_v1_msgs::msg::SteeringFactorArrayProvider> m_steeringFactorArrayPubProvider;
  std::mutex mutex_;
  SteeringFactorArray registered_steering_factors_;

  // domain ID and processed spec
  int64_t domain_id_;
  std::string spec_;
};

}  // namespace steering_factor_interface

#endif  // BEHAVIOR_PATH_PLANNER__STEERING_FACTOR_INTERFACE_HPP_
