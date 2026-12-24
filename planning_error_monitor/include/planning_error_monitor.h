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

#include "planning_error_monitorBase.h"
#include "debug_marker.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#include "diagnostic_updater/diagnostic_updater.h"
#include "diagnostic_updater/diagnostic_status_wrapper.h"
#include <tier4_autoware_utils/tier4_autoware_utils.h>

using namespace acfw::rte;

namespace wch_design
{
namespace planning_diagnostics
{

using AC_ROS::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using diagnostic_updater::DiagnosticStatusWrapper;
using diagnostic_updater::Updater;
using tier4_autoware_utils::calcDistance2d;
using tier4_autoware_utils::calcCurvature;

class Planning_error_monitor : public Planning_error_monitorBase
{
public:
    static constexpr const char* CS_LOADER_SPACE
        = "planning__planning_error_monitor";

    Planning_error_monitor(acfw::rte::exec::Runnable::RunnableId runnableId,
        std::string runnableConfig);

    using Planning_error_monitorBase::Planning_error_monitorBase;
    ~Planning_error_monitor() noexcept = default;

    bool init() noexcept override;

    // void onCurrentTrajectory(const Trajectory::ConstSharedPtr msg);
    void onTimer(const core::ContextInfo& context,
        services::Timer::CycleId cycle);
    bool initTimer(const int& period_ms, const int& delay);
    void onTrajectoryPointValueChecker(DiagnosticStatusWrapper& stat);
    void onTrajectoryIntervalChecker(DiagnosticStatusWrapper& stat);
    void onTrajectoryCurvatureChecker(DiagnosticStatusWrapper& stat);
    void onTrajectoryRelativeAngleChecker(DiagnosticStatusWrapper& stat);
    void onTrajectoryAccelerationChecker(DiagnosticStatusWrapper& stat);

    static bool checkTrajectoryAcceleration(const Trajectory& traj,
        const double max_acceleration_threshold,
        const double min_acceleration_threshold,
        std::string& error_msg);
    static bool checkTrajectoryRelativeAngle(const Trajectory& traj,
        const double relative_angle_threshold,
        const double min_dist_threshold,
        std::string& error_msg,
        Planning_error_monitor_debug& debug_marker);
    static bool checkTrajectoryPointValue(const Trajectory& traj,
        std::string& error_msg);
    static bool checkTrajectoryInterval(const Trajectory& traj,
        const double& interval_threshold,
        std::string& error_msg,
        Planning_error_monitor_debug& debug_marker);
    static bool checkTrajectoryCurvature(const Trajectory& traj,
        const double& curvature_threshold,
        const double& distance_threshold,
        std::string& error_msg,
        Planning_error_monitor_debug& debug_marker);

private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_PLANNING_ERROR_MONITOR()

    static bool checkFinite(const TrajectoryPoint& p);
    static size_t getIndexAfterDistance(const Trajectory& traj,
        const size_t curr_id,
        const double distance);

    // ROS
    Updater updater_;

    std::shared_ptr<Trajectory> current_trajectory_;

    // Parameter
    std::string run_mode_ = "final_output";
    double error_interval_ = 40.0;
    double error_curvature_ = 0.07;
    double error_sharp_angle_ = 0.42;
    double ignore_too_close_points_ = 0.01;
    double error_max_acceleration_ = 3.0;
    double error_min_acceleration_ = -5.0;
    double max_cumulative_distance_ = 15.0;

    Planning_error_monitor_debug debug_marker_;

    services::Timer timer_;

    int domain_id_ = 0;
};

}  // namespace planning_diagnostics
}  // namespace wch_design
