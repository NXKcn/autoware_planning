// Copyright 2021 Tier IV, Inc.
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

#ifndef MOTION_VELOCITY_SMOOTHER__SMOOTHER__SMOOTHER_BASE_HPP_
#define MOTION_VELOCITY_SMOOTHER__SMOOTHER__SMOOTHER_BASE_HPP_

#include "motion_utils/trajectory/trajectory.h"
#include "motion_velocity_smoother/resample.h"
#include "motion_velocity_smoother/trajectory_utils.h"
#include "tier4_autoware_utils/geometry/geometry.h"
#include "vehicle_info_util/vehicle_info_util.h"

#include "autoware_auto_planning_msgs_ros2_event.h"

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include "boost/optional.hpp"

#include <limits>
#include <vector>

#include "acfw/rte/services/Logger.h"

#include "geometry_msgs.h"

namespace motion_velocity_smoother
{
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using TrajectoryPoints = std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>;
using vehicle_info_util::VehicleInfoUtil;


class SmootherBase
{
public:
  struct BaseParam
  {
    double max_accel = 2.0;   // max acceleration in planning [m/s2] > 0
    double min_decel = -5.0;   // min deceleration in planning [m/s2] < 0
    double stop_decel = -2.0;  // deceleration at a stop point [m/s2] <= 0
    double max_jerk = 0.3;
    double min_jerk = -0.3;
    double max_lateral_accel = 5.0;                     // max lateral acceleration [m/ss] > 0
    double min_decel_for_lateral_acc_lim_filter = -3.0;  // deceleration limit applied in the lateral acceleration filter to avoid sudden braking.
    double min_curve_velocity = 1.38;                    // min velocity at curve [m/s]
    double decel_distance_before_curve = 5.0;  // distance before slow down for lateral acc at a curve
    double decel_distance_after_curve = 5.0;   // distance after slow down for lateral acc at a curve
    double max_steering_angle_rate = 30.0;      // max steering angle rate [degree/s]
    double wheel_base;                   // wheel base [m]
    double sample_ds = 0.1;                    // distance between trajectory points [m]
    double curvature_threshold = 0.001;  // look-up distance of Trajectory point for calculation of steering angle limit [m]
    double curvature_calculation_distance = 1.0;  // threshold steering degree limit to trigger steeringRateLimit [degree]
    resampling::ResampleParamCS resample_param;
    
    void updateParams()
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "normal_max_acc"});
        max_accel = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "normal_min_acc"});
        min_decel = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "stop_decel"});
        stop_decel = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "normal_max_jerk"});
        max_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "normal_min_jerk"});
        min_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "max_lateral_accel"});
        max_lateral_accel = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "min_decel_for_lateral_acc_lim_filter"});
        min_decel_for_lateral_acc_lim_filter = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "min_curve_velocity"});
        min_curve_velocity = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "decel_distance_before_curve"});
        decel_distance_before_curve = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "decel_distance_after_curve"});
        decel_distance_after_curve = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "max_steering_angle_rate"});
        max_steering_angle_rate = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "resample_ds"});
        sample_ds = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "curvature_threshold"});
        curvature_threshold = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "curvature_calculation_distance"});
        curvature_calculation_distance = csValue;
    }
  };

  explicit SmootherBase();
  virtual ~SmootherBase() = default;
  virtual bool apply(
    const double initial_vel, const double initial_acc, const TrajectoryPoints & input,
    TrajectoryPoints & output, std::vector<TrajectoryPoints> & debug_trajectories) = 0;

  virtual TrajectoryPoints resampleTrajectory(
    const TrajectoryPoints & input, const double v0, const AC_ROS::geometry_msgs::msg::Pose & current_pose,
    const double nearest_dist_threshold, const double nearest_yaw_threshold) = 0;

  virtual boost::optional<TrajectoryPoints> applyLateralAccelerationFilter(
    const TrajectoryPoints & input, [[maybe_unused]] const double v0 = 0.0,
    [[maybe_unused]] const double a0 = 0.0,
    [[maybe_unused]] const bool enable_smooth_limit = false);

  boost::optional<TrajectoryPoints> applySteeringRateLimit(const TrajectoryPoints & input);

  double getMaxAccel();
  double getMinDecel();
  double getMaxJerk();
  double getMinJerk();

protected:
  BaseParam base_param_;
};
}  // namespace motion_velocity_smoother

#endif  // MOTION_VELOCITY_SMOOTHER__SMOOTHER__SMOOTHER_BASE_HPP_
