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

#ifndef MOTION_VELOCITY_SMOOTHER__SMOOTHER__ANALYTICAL_JERK_CONSTRAINED_SMOOTHER__ANALYTICAL_JERK_CONSTRAINED_SMOOTHER_HPP_  // NOLINT
#define MOTION_VELOCITY_SMOOTHER__SMOOTHER__ANALYTICAL_JERK_CONSTRAINED_SMOOTHER__ANALYTICAL_JERK_CONSTRAINED_SMOOTHER_HPP_  // NOLINT

#include "motion_utils/trajectory/trajectory.h"
#include "motion_velocity_smoother/smoother/analytical_jerk_constrained_smoother/velocity_planning_utils.h"
#include "motion_velocity_smoother/smoother/smoother_base.h"
#include "transform_frame_ac/tf2/utils.h"

#include "autoware_auto_planning_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include <string>
#include <utility>
#include <vector>

namespace motion_velocity_smoother
{
class AnalyticalJerkConstrainedSmoother : public SmootherBase
{
public:
  struct Param
  {
    struct
    {
      double ds_resample = 0.1;
      int num_resample = 1;
      double delta_yaw_threshold = 0.785;
    } resample;
    struct
    {
      bool enable_constant_velocity_while_turning = false;
      double constant_velocity_dist_threshold = 20.0;
    } latacc;
    struct
    {
      double max_acc = 2.0;
      double min_acc = -5.0;
      double max_jerk = 0.3;
      double min_jerk = -0.3;
      double kp = 0.1;
    } forward;
    struct
    {
      double start_jerk = -0.1;
      double min_jerk_mild_stop = -0.3;
      double min_jerk = -0.3;
      double min_acc_mild_stop = -2.0;
      double min_acc = -5.0;
      double span_jerk = -0.01;
    } backward;
    
    void updateParams()
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "resample_ds_resample"});
        resample.ds_resample = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "resample_num_resample"});
        resample.num_resample = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "resample_delta_yaw_threshold"});
        resample.delta_yaw_threshold = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "latacc_enable_constant_velocity_while_turning"});
        latacc.enable_constant_velocity_while_turning = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "latacc_constant_velocity_dist_threshold"});
        latacc.constant_velocity_dist_threshold = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "forward_max_acc"});
        forward.max_acc = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "forward_min_acc"});
        forward.min_acc = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "forward_max_jerk"});
        forward.max_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "forward_min_jerk"});
        forward.min_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "forward_kp"});
        forward.kp = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "backward_start_jerk"});
        backward.start_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "backward_min_jerk_mild_stop"});
        backward.min_jerk_mild_stop = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "backward_min_jerk"});
        backward.min_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "backward_min_acc_mild_stop"});
        backward.min_acc_mild_stop = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "backward_min_acc"});
        backward.min_acc = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "backward_span_jerk"});
        backward.span_jerk = csValue;
    }
  };

  explicit AnalyticalJerkConstrainedSmoother();

  bool apply(
    const double initial_vel, const double initial_acc, const TrajectoryPoints & input,
    TrajectoryPoints & output, std::vector<TrajectoryPoints> & debug_trajectories) override;

  TrajectoryPoints resampleTrajectory(
    const TrajectoryPoints & input, [[maybe_unused]] const double v0,
    [[maybe_unused]] const AC_ROS::geometry_msgs::msg::Pose & current_pose,
    [[maybe_unused]] const double nearest_dist_threshold,
    [[maybe_unused]] const double nearest_yaw_threshold) override;

  boost::optional<TrajectoryPoints> applyLateralAccelerationFilter(
    const TrajectoryPoints & input, [[maybe_unused]] const double v0,
    [[maybe_unused]] const double a0,
    [[maybe_unused]] const bool enable_smooth_limit) override;

private:
  Param smoother_param_;

  bool searchDecelTargetIndices(
    const TrajectoryPoints & trajectory, const size_t closest_index,
    std::vector<std::pair<size_t, double>> & decel_target_indices) const;
  bool applyForwardJerkFilter(
    const TrajectoryPoints & base_trajectory, const size_t start_index, const double initial_vel,
    const double initial_acc, Param & params, TrajectoryPoints & output_trajectory);
  bool applyBackwardDecelFilter(
    const std::vector<size_t> & start_indices, const size_t decel_target_index,
    const double decel_target_vel, Param & params,
    TrajectoryPoints & output_trajectory);
  bool calcEnoughDistForDecel(
    const TrajectoryPoints & trajectory, const size_t start_index, const double decel_target_vel,
    const double planning_jerk, Param & params, const std::vector<double> & dist_to_target,
    bool & is_enough_dist, int & type, std::vector<double> & times, double & stop_dist) const;
  bool applyDecelVelocityFilter(
    const size_t decel_start_index, const double decel_target_vel, const double planning_jerk,
    Param & params, const int type, const std::vector<double> & times,
    TrajectoryPoints & output_trajectory) const;

  // debug
  std::string strTimes(const std::vector<double> & times) const;
  std::string strStartIndices(const std::vector<size_t> & start_indices) const;
};
}  // namespace motion_velocity_smoother

// clang-format off
#endif  // MOTION_VELOCITY_SMOOTHER__SMOOTHER__ANALYTICAL_JERK_CONSTRAINED_SMOOTHER__ANALYTICAL_JERK_CONSTRAINED_SMOOTHER_HPP_  // NOLINT
// clang-format on
