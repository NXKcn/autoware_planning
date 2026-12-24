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

#include "geometry_msgs.h"
#include "visualization_msgs.h"
#include "visualization_msgs_ros2_event.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace acfw::rte;

class Planning_error_monitor_debug
{
public:
    static constexpr const char* CS_LOADER_SPACE
        = "planning__planning_error_monitor";

    Planning_error_monitor_debug();

    void pushPoseMarker(const AC_ROS::geometry_msgs::msg::Pose& pose,
        const std::string& ns,
        int id = 0);
    void clearPoseMarker(const std::string& ns);
    void publish(ACRT::visualization_msgs::msg::MarkerArray& event);

private:
    AC_ROS::visualization_msgs::msg::MarkerArray marker_array_;
    std::map<std::string, int> marker_id_;
    bool initialized = false;
    double marker_scale_ = 1.0;

    int getMarkerId(const std::string& ns)
    {
        if (marker_id_.count(ns) == 0)
        {
            marker_id_[ns] = 0.0;
        }
        return marker_id_[ns]++;
    }

    void clearMarkerId(const std::string& ns)
    {
        marker_id_[ns] = 0;
    }
};
