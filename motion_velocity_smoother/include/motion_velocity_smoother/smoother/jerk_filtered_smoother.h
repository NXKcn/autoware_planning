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

#ifndef MOTION_VELOCITY_SMOOTHER__SMOOTHER__JERK_FILTERED_SMOOTHER_HPP_
#define MOTION_VELOCITY_SMOOTHER__SMOOTHER__JERK_FILTERED_SMOOTHER_HPP_

#include "motion_utils/trajectory/trajectory.h"
#include "motion_velocity_smoother/smoother/smoother_base.h"
#include "osqp_interface/osqp_interface.h"
#include "tier4_autoware_utils/geometry/geometry.h"

#include "autoware_auto_planning_msgs_ros2_event.h"

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include "boost/optional.hpp"

#include <vector>

namespace motion_velocity_smoother
{
class JerkFilteredSmoother : public SmootherBase
{
public:
  struct Param
  {
    double jerk_weight = 0.1;
    double over_v_weight = 100000.0;
    double over_a_weight = 5000.0;
    double over_j_weight = 2000.0;
    double jerk_filter_ds = 0.01;
    
    void updateParams()
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "JerkFiltered_jerk_weight"});
        jerk_weight = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "JerkFiltered_over_v_weight"});
        over_v_weight = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "JerkFiltered_over_a_weight"});
        over_a_weight = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "JerkFiltered_over_j_weight"});
        over_j_weight = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "jerk_filter_ds"});
        jerk_filter_ds = csValue;
    }
  };

  explicit JerkFilteredSmoother();

  bool apply(
    const double initial_vel, const double initial_acc, const TrajectoryPoints & input,
    TrajectoryPoints & output, std::vector<TrajectoryPoints> & debug_trajectories) override;

  TrajectoryPoints resampleTrajectory(
    const TrajectoryPoints & input, [[maybe_unused]] const double v0,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose, const double nearest_dist_threshold,
    const double nearest_yaw_threshold)  override;

private:
  Param smoother_param_;
  autoware::common::osqp::OSQPInterface qp_solver_;

  TrajectoryPoints forwardJerkFilter(
    const double v0, const double a0, const double a_max, const double a_stop, const double j_max,
    const TrajectoryPoints & input) const;
  TrajectoryPoints backwardJerkFilter(
    const double v0, const double a0, const double a_min, const double a_stop, const double j_min,
    const TrajectoryPoints & input) const;
  TrajectoryPoints mergeFilteredTrajectory(
    const double v0, const double a0, const double a_min, const double j_min,
    const TrajectoryPoints & forward_filtered, const TrajectoryPoints & backward_filtered) const;
};
}  // namespace motion_velocity_smoother

#endif  // MOTION_VELOCITY_SMOOTHER__SMOOTHER__JERK_FILTERED_SMOOTHER_HPP_
