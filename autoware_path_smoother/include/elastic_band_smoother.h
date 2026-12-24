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

#include "elastic_band_smootherBase.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#include "acfw/rte/services/Logger.h"

#include "autoware/motion_utils/trajectory/trajectory.h"
#include "autoware/path_smoother/common_structs.h"
#include "autoware/path_smoother/elastic_band.h"
#include "autoware/path_smoother/replan_checker.h"
#include "autoware/path_smoother/type_alias.h"
// #include "autoware_utils/ros/logger_level_configure.h"
// #include "autoware_utils/ros/polling_subscriber.h"

// #include <autoware_utils/ros/published_time_publisher.h>

#include "autoware_auto_planning_msgs.h"
#include "autoware_planning_msgs.h"
#include "visualization_msgs.h"
#include "tier4_debug_msgs.h"
#include "autoware_internal_debug_msgs.h"
#include "nav_msgs.h"

#include <algorithm>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <iostream>

using namespace acfw::rte;
using namespace autoware::path_smoother;
using namespace acfw::cs::client;

namespace wch_design
{
namespace planning
{

class Elastic_band_smoother : public Elastic_band_smootherBase
{
public:
    using Elastic_band_smootherBase::Elastic_band_smootherBase;

    ~Elastic_band_smoother() noexcept = default;

    bool init() noexcept override;

    // NOTE: This is for the autoware_path_smoother package which utilizes the following
    // instance.
    EBPathSmoother* getElasticBandSmoother() const { return eb_path_smoother_ptr_; }


private:
    class DrivingDirectionChecker
    {
    public:
    bool isDrivingForward(const std::vector<PathPoint> & path_points)
    {
        const auto is_driving_forward = autoware::motion_utils::isDrivingForward(path_points);
        is_driving_forward_ = is_driving_forward ? is_driving_forward.value() : is_driving_forward_;
        return is_driving_forward_;
    }

    private:
    bool is_driving_forward_{true};
    };
    DrivingDirectionChecker driving_direction_checker_{};

    // argument variables
    mutable std::shared_ptr<TimeKeeper> time_keeper_ptr_{nullptr};
  
    // flags for some functions
    bool enable_debug_info_;
    std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> ego_state_ptr{nullptr};
  
    // algorithms
    EBPathSmoother* eb_path_smoother_ptr_ = nullptr;
    std::shared_ptr<ReplanChecker> replan_checker_ptr_{nullptr};
  
    // parameters
    CommonParam common_param_{};
    EgoNearestParam ego_nearest_param_{};
  
    // variables for previous information
    std::shared_ptr<std::vector<TrajectoryPoint>> prev_optimized_traj_points_ptr_;
  
    // parameter callback
    bool onParam(const CSValues& changedValues);
  
    // subscriber callback function
    void onPath(const std::shared_ptr<Path> path_ptr);
  
    // reset functions
    void initializePlanning();
    void resetPreviousData();
  
    // main functions
    bool isDataReady(
      const Path & path, const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> ego_state_ptr) const;
    void applyInputVelocity(
      std::vector<TrajectoryPoint> & output_traj_points,
      const std::vector<TrajectoryPoint> & input_traj_points,
      const AC_ROS::geometry_msgs::msg::Pose & ego_pose) const;
    std::vector<TrajectoryPoint> extendTrajectory(
      const std::vector<TrajectoryPoint> & traj_points,
      const std::vector<TrajectoryPoint> & optimized_points) const;
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_ELASTIC_BAND_SMOOTHER()
};


}
}