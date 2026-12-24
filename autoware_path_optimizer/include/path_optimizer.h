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

#include "path_optimizerBase.h"
// // #include "cs_wrapper/cs_wrapper.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#include "acfw/rte/services/Logger.h"

#include "autoware/motion_utils/trajectory/trajectory.h"
#include "autoware/path_optimizer/common_structs.h"
#include "autoware/path_optimizer/mpt_optimizer.h"
#include "autoware/path_optimizer/replan_checker.h"
#include "autoware/path_optimizer/type_alias.h"
#include "autoware/path_optimizer/utils/conditional_timer.h"
// #include "autoware_utils/ros/logger_level_configure.h"
// #include "autoware_utils/ros/polling_subscriber.h"
#include "autoware_utils/system/stop_watch.h"
#include "autoware_utils/system/time_keeper.h"
#include "vehicle_info_util/vehicle_info_util.h"

// #include <autoware_utils/ros/published_time_publisher.h>
#include "diagnostic_updater/diagnostic_updater.h"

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

using namespace acfw::rte;
using namespace autoware::path_optimizer;
using namespace acfw::cs::client;

namespace wch_design
{
namespace planning
{
class Path_optimizer : public Path_optimizerBase
{
public:
    using Path_optimizerBase::Path_optimizerBase;

    ~Path_optimizer() noexcept = default;

    bool init() noexcept override;

// NOTE: This is for the static_centerline_generator package which utilizes the following
  // instance.
  MPTOptimizer* getMPTOptimizer() const { return mpt_optimizer_ptr_; }

  // private:
protected:  // for the static_centerline_generator package
  // TODO(murooka) move this node to common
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
  vehicle_info_util::VehicleInfo vehicle_info_{};
  mutable std::shared_ptr<DebugData> debug_data_ptr_{nullptr};
  mutable std::shared_ptr<autoware_utils::TimeKeeper> time_keeper_{nullptr};
  mutable std::shared_ptr<ConditionalTimer> conditional_timer_{nullptr};

  // flags for some functions
  bool enable_pub_debug_marker_;
  bool enable_pub_extra_debug_marker_;
  bool enable_debug_info_;
  bool enable_outside_drivable_area_stop_;
  bool enable_skip_optimization_;
  bool enable_reset_prev_optimization_;
  bool is_optimization_failed_{false};
  bool use_footprint_polygon_for_outside_drivable_area_check_;

  // core algorithms
  std::shared_ptr<ReplanChecker> replan_checker_ptr_{nullptr};
  MPTOptimizer* mpt_optimizer_ptr_ = nullptr;

  // parameters
  TrajectoryParam traj_param_{};
  EgoNearestParam ego_nearest_param_{};

  // parameter callback
  bool onParam(const CSValues& changedValues);

  // subscriber callback function
  void onPath(const std::shared_ptr<Path> path_ptr);

  // reset functions
  void initializePlanning();
  void resetPreviousData();

  // main functions
  bool checkInputPath(const Path & path) const;
  PlannerData createPlannerData(
    const Path & path, const std::shared_ptr<Odometry> ego_odom_ptr) const;
  std::vector<TrajectoryPoint> generateOptimizedTrajectory(const PlannerData & planner_data);
  std::vector<TrajectoryPoint> extendTrajectory(
    const std::vector<TrajectoryPoint> & traj_points,
    const std::vector<TrajectoryPoint> & optimized_points) const;
  void publishDebugData(const Header & header);
  void onCheckPathOptimizationValid(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // functions in generateOptimizedTrajectory
  std::vector<TrajectoryPoint> optimizeTrajectory(const PlannerData & planner_data);
  std::vector<TrajectoryPoint> getPrevOptimizedTrajectory(
    const std::vector<TrajectoryPoint> & traj_points) const;
  void applyInputVelocity(
    std::vector<TrajectoryPoint> & output_traj_points,
    const std::vector<TrajectoryPoint> & input_traj_points,
    const AC_ROS::geometry_msgs::msg::Pose & ego_pose) const;
  void insertZeroVelocityOutsideDrivableArea(
    const PlannerData & planner_data, std::vector<TrajectoryPoint> & traj_points);
  void publishVirtualWall(const AC_ROS::geometry_msgs::msg::Pose & stop_pose);
  void publishDebugMarkerOfOptimization(const std::vector<TrajectoryPoint> & traj_points);

private:
  double vehicle_stop_margin_outside_drivable_area_;
  std::shared_ptr<Odometry> ego_odom_sub_ptr_{nullptr};

  // std::unique_ptr<autoware_utils::LoggerLevelConfigure> logger_configure_;

  // std::unique_ptr<autoware_utils::PublishedTimePublisher> published_time_publisher_;

  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch_;

  // diag
  diagnostic_updater::Updater updater_{*this};
  // Do not change the macro! It's the soa callbacks declare. 
  SOA_CALLBACK_DECLARE_FOR_PATH_OPTIMIZER()
};


}
}