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
#ifndef SURROUND_OBSTACLE_CHECKER__NODE_HPP_
#define SURROUND_OBSTACLE_CHECKER__NODE_HPP_

#pragma once

#include "surround_obstacle_checkerBase.h"

#include "debug_marker.h"

#include <motion_utils/motion_utils.h>

#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include <vehicle_info_util/vehicle_info_util.h>

#include "nav_msgs_ros2_event.h"
#include "autoware_auto_perception_msgs_ros2_event.h"
#include "sensor_msgs_ros2_event.h"
#include "tier4_planning_msgs_ros2_event.h"
#include "diagnostic_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"
#include "visualization_msgs_ros2_event.h"

#include <transform_frame_ac/tf2/utils.h>
#include <transform_frame_ac/tf2_acos/transform_listener.h>
#include <acfw/rte/services/Timer.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace acfw::rte;


namespace surround_obstacle_checker
{

using ACRT::autoware_auto_perception_msgs::msg::PredictedObjects;
using namespace AC_ROS::autoware_auto_perception_msgs::msg;
using AC_ROS::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using motion_utils::VehicleStopChecker;
using ACRT::tier4_planning_msgs::msg::VelocityLimit;
using ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand;
using vehicle_info_util::VehicleInfo;

using Obstacle = std::pair<double /* distance */, AC_ROS::geometry_msgs::msg::Point>;

enum class State { PASS, STOP };

class Surround_obstacle_checker : public wch_design::planning::Surround_obstacle_checkerBase
{
public:
    using Surround_obstacle_checkerBase::Surround_obstacle_checkerBase;

    ~Surround_obstacle_checker() noexcept = default;

    bool init() noexcept override;

    struct NodeParam
    {
        bool use_pointcloud;
        bool use_dynamic_object;
        bool is_surround_obstacle;
        // For preventing chattering,
        // surround_check_recover_distance_ must be  bigger than surround_check_distance_
        double surround_check_recover_distance;
        double surround_check_distance;
        double state_clear_time;
        bool publish_debug_footprints;
    };

private:

    void onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle);

    void initTimer(const int &period_ms, const int &delay);

    boost::optional<Obstacle> getNearestObstacle() const;

    boost::optional<Obstacle> getNearestObstacleByPointCloud() const;

    boost::optional<Obstacle> getNearestObstacleByDynamicObject() const;

    bool isStopRequired(const bool is_obstacle_found, const bool is_stopped);

    services::Timer timer_;

    // stop checker
    std::unique_ptr<VehicleStopChecker> vehicle_stop_checker_;

    // tf listener
    transform_frame_ac::tf2_acos::TransformListener* tf_listener_ = nullptr;

    // debug
    SurroundObstacleCheckerDebugNode* debug_ptr_ = nullptr;

    // parameter
    NodeParam node_param_;
    vehicle_info_util::VehicleInfo vehicle_info_;

    // data
    std::shared_ptr<ACRT::nav_msgs::msg::Odometry> odometry_ptr_;
    std::shared_ptr<ACRT::sensor_msgs::msg::PointCloud2> pointcloud_ptr_;
    std::shared_ptr<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects> object_ptr_;

    // State Machine
    State state_ = State::PASS;
    std::shared_ptr<const AC_ROS::builtin_interfaces::msg::Time> last_obstacle_found_time_;

    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_SURROUND_OBSTACLE_CHECKER()
};


}  // namespace surround_obstacle_checker

#endif  // SURROUND_OBSTACLE_CHECKER__NODE_HPP_