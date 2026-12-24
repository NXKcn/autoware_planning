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

#include <iostream>
#include <chrono>
#include <sstream>
#include <iomanip> 
#include "RTCInterface.h"

namespace
{
using RTC_Module = ACRT::tier4_rtc_msgs::msg::Module;
using AC_ROS::unique_identifier_msgs::msg::UUID;

std::string to_string(const AC_ROS::unique_identifier_msgs::msg::UUID & uuid)
{
  std::stringstream ss;
  for (auto i = 0; i < 16; ++i) {
    ss << std::hex << std::setfill('0') << std::setw(2) << +uuid.uuid[i];
  }
  return ss.str();
}

bool cmp(const UUID & uuid1,const UUID & uuid2)
{
  for (auto i = 0; i < 16; ++i) {
    if(uuid1.uuid[i] == uuid2.uuid[i]){
      continue;
    }
    else{
      return false;
    }
  }
  return true;
}

RTC_Module getModuleType(const std::string & module_name)
{
  RTC_Module module;
  if (module_name == "blind_spot") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::BLIND_SPOT;
  } else if (module_name == "crosswalk") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::CROSSWALK;
  } else if (module_name == "detection_area") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::DETECTION_AREA;
  } else if (module_name == "intersection") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::INTERSECTION;
  } else if (module_name == "no_stopping_area") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::NO_STOPPING_AREA;
  } else if (module_name == "occlusion_spot") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::OCCLUSION_SPOT;
  } else if (module_name == "stop_line") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::NONE;
  } else if (module_name == "traffic_light") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::TRAFFIC_LIGHT;
  } else if (module_name == "virtual_traffic_light") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::TRAFFIC_LIGHT;
  } else if (module_name == "lane_change_left") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::LANE_CHANGE_LEFT;
  } else if (module_name == "lane_change_right") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::LANE_CHANGE_RIGHT;
  } else if (module_name == "avoidance_left") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::AVOIDANCE_LEFT;
  } else if (module_name == "avoidance_right") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::AVOIDANCE_RIGHT;
  } else if (module_name == "pull_over") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::PULL_OVER;
  } else if (module_name == "pull_out") {
    module.type = AC_ROS::tier4_rtc_msgs::msg::Module_Constants::PULL_OUT;
  }
  return module;
}



}  // namespace
namespace planning
{
namespace rtc_interface
{
RTCInterface::RTCInterface(exec::Runnable& r, const std::string & name, int domain_id)
  : RTCInterfaceBase{r, name, domain_id}{
    is_auto_mode_ = false;
    is_locked_ = false;
    // Module
    module_.type = getModuleType(name).type;
}
//Call it once when the runnable start this module
bool RTCInterface::startup()
{
    auto ret = RTCInterfaceBase::startup();
    if (!ret)
    {
        ErrorLog("RTCInterface module startup failure !");
        return false;
    }
    // std::cout << " RTCInterface()::startup()::name = " << name_ << std::endl;
    return true;
}


void RTCInterface::publishCooperateStatus(const Time & stamp)
{
  std::lock_guard<std::mutex> lock(mutex_);
  registered_status_.stamp = stamp;
  // pub_statuses_->publish(registered_status_);
  m_cooperateStatusPubProvider.sendEvent(&registered_status_);
}

// void RTCInterface::onCooperateCommandService(
//   const CooperateCommands::Request::SharedPtr request,
//   const CooperateCommands::Response::SharedPtr responses)
// {
//   std::lock_guard<std::mutex> lock(mutex_);

//   responses->responses = validateCooperateCommands(request->commands);

//   if (isLocked()) {
//     stored_commands_ = request->commands;
//     return;
//   }

//   updateCooperateCommandStatus(request->commands);
// }

std::vector<CooperateResponse> RTCInterface::validateCooperateCommands(
  const std::vector<CooperateCommand> & commands)
{
  std::vector<CooperateResponse> responses;

  for (const auto & command : commands) {
    CooperateResponse response;
    response.uuid = command.uuid;
    response.module_0 = command.module_0;

    const auto itr = std::find_if(
      registered_status_.statuses.begin(), registered_status_.statuses.end(),
      [&](const auto & s) { return cmp(s.uuid, command.uuid); });
    if (itr != registered_status_.statuses.end()) {
      response.success = true;
    } else {
      response.success = false;
    }
    responses.push_back(response);
  }

  return responses;
}

void RTCInterface::updateCooperateCommandStatus(const std::vector<CooperateCommand> & commands)
{
  for (const auto & command : commands) {
    const auto itr = std::find_if(
      registered_status_.statuses.begin(), registered_status_.statuses.end(),
      [&](const auto & s) { return cmp(s.uuid, command.uuid); });

    // Update command if the command has been already received
    if (itr != registered_status_.statuses.end()) {
      itr->command_status = command.command;
      itr->auto_mode = false;
      is_auto_mode_ = false;
    }
  }
}

// void RTCInterface::onAutoModeService(
//   const AutoMode::Request::SharedPtr request, const AutoMode::Response::SharedPtr response)
// {
//   std::lock_guard<std::mutex> lock(mutex_);
//   is_auto_mode_ = request->enable;
//   for (auto & status : registered_status_.statuses) {
//     status.auto_mode = request->enable;
//   }
//   response->success = true;
// }

void RTCInterface::updateCooperateStatus(
  const UUID & uuid, const bool safe, const double start_distance, const double finish_distance,
  const Time & stamp)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Find registered status which has same uuid
  const auto itr = std::find_if(
    registered_status_.statuses.begin(), registered_status_.statuses.end(),
    [&](const auto & s) { return cmp(s.uuid, uuid); });

  // If there is no registered status, add it
  if (itr == registered_status_.statuses.end()) {
    CooperateStatus status;
    status.stamp = stamp;
    status.uuid = uuid;
    status.module_0 = module_;
    status.safe = safe;
    status.command_status.type = AC_ROS::tier4_rtc_msgs::msg::Command_Constants::DEACTIVATE;
    status.start_distance = start_distance;
    status.finish_distance = finish_distance;
    status.auto_mode = is_auto_mode_;
    registered_status_.statuses.push_back(status);
    return;
  }

  // If the registered status is found, update status
  itr->stamp = stamp;
  itr->safe = safe;
  itr->start_distance = start_distance;
  itr->finish_distance = finish_distance;
  itr->auto_mode = is_auto_mode_;
}

void RTCInterface::removeCooperateStatus(const UUID & uuid)
{
  std::lock_guard<std::mutex> lock(mutex_);
  removeStoredCommand(uuid);
  // Find registered status which has same uuid and erase it
  const auto itr = std::find_if(
    registered_status_.statuses.begin(), registered_status_.statuses.end(),
    [&](const auto & s) { return cmp(s.uuid, uuid); });

  if (itr != registered_status_.statuses.end()) {
    registered_status_.statuses.erase(itr);
    return;
  }
}

void RTCInterface::removeStoredCommand(const UUID & uuid)
{
  // Find stored command which has same uuid and erase it
  const auto itr = std::find_if(
    stored_commands_.begin(), stored_commands_.end(), [uuid](auto & s) { return cmp(s.uuid, uuid); });

  if (itr != stored_commands_.end()) {
    stored_commands_.erase(itr);
    return;
  }
}

void RTCInterface::clearCooperateStatus()
{
  std::lock_guard<std::mutex> lock(mutex_);
  registered_status_.statuses.clear();
  stored_commands_.clear();
}

bool RTCInterface::isActivated(const UUID & uuid)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto itr = std::find_if(
    registered_status_.statuses.begin(), registered_status_.statuses.end(),
    [&](const auto & s) { return cmp(s.uuid, uuid); });

  if (itr != registered_status_.statuses.end()) {
    if (itr->auto_mode) {
      return itr->safe;
    } else {
      return itr->command_status.type == AC_ROS::tier4_rtc_msgs::msg::Command_Constants::ACTIVATE;
    }
  }
  return false;
}

bool RTCInterface::isRegistered(const UUID & uuid)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto itr = std::find_if(
    registered_status_.statuses.begin(), registered_status_.statuses.end(),
    [&](const auto & s) { return cmp(s.uuid, uuid); });
  return itr != registered_status_.statuses.end();
}

void RTCInterface::lockCommandUpdate() { is_locked_ = true; }

void RTCInterface::unlockCommandUpdate()
{
  is_locked_ = false;
  updateCooperateCommandStatus(stored_commands_);
}

bool RTCInterface::isLocked() const { return is_locked_; }

}
}