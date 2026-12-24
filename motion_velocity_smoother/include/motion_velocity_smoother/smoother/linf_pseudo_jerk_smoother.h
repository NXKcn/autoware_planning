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

#ifndef MOTION_VELOCITY_SMOOTHER__SMOOTHER__LINF_PSEUDO_JERK_SMOOTHER_HPP_
#define MOTION_VELOCITY_SMOOTHER__SMOOTHER__LINF_PSEUDO_JERK_SMOOTHER_HPP_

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
class LinfPseudoJerkSmoother : public SmootherBase
{
public:
  struct Param
  {
    double pseudo_jerk_weight = 0.1;
    double over_v_weight = 100000.0;
    double over_a_weight = 5000.0;
    
    void updateParams()
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "Linf_pseudo_jerk_weight"});
        pseudo_jerk_weight = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "Linf_over_v_weight"});
        over_v_weight = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "Linf_over_a_weight"});
        over_a_weight = csValue;
    }
  };

  explicit LinfPseudoJerkSmoother();

  bool apply(
    const double initial_vel, const double initial_acc, const TrajectoryPoints & input,
    TrajectoryPoints & output, std::vector<TrajectoryPoints> & debug_trajectories) override;

  TrajectoryPoints resampleTrajectory(
    const TrajectoryPoints & input, const double v0, const AC_ROS::geometry_msgs::msg::Pose & current_pose,
    const double nearest_dist_threshold, const double nearest_yaw_threshold)  override;

private:
  Param smoother_param_;
  autoware::common::osqp::OSQPInterface qp_solver_;
};
}  // namespace motion_velocity_smoother

#endif  // MOTION_VELOCITY_SMOOTHER__SMOOTHER__LINF_PSEUDO_JERK_SMOOTHER_HPP_
