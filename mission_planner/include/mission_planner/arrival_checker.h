// Copyright 2022 TIER IV, Inc.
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

#ifndef MISSION_PLANNER__ARRIVAL_CHECKER_HPP_
#define MISSION_PLANNER__ARRIVAL_CHECKER_HPP_

#include <motion_utils/motion_utils.h>
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include "geometry_msgs.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"

namespace planning
{
namespace mission_planner
{
#define MISSION_PLANNER_PARAM_SPACE "planning__mission_planner"
class ArrivalChecker
{
public:
  ArrivalChecker();
  void reset_goal();
  void reset_goal(const AC_ROS::geometry_msgs::msg::PoseStamped & goal);
  bool is_arrived(const AC_ROS::geometry_msgs::msg::PoseStamped & pose,const std::optional<double> &distance_override) const;
  bool is_lift_arrived(const AC_ROS::geometry_msgs::msg::PoseStamped & pose, const std::optional<double> &lift_distance_override) const;
  const std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> &get_goal_pose() const{
    return goal_pose_;
  }

// private:
  mutable double distance_ = 1.0;
  mutable double duration_ = 1.0;
  mutable double angle_    = 45.0;
  mutable double lift_distance_;
  std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> goal_pose_;
  motion_utils::VehicleStateCheckerModule* vehicle_stop_checker_ = nullptr;
  std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> stop_point_pose_;
};

}  // namespace mission_planner
}
#endif  // MISSION_PLANNER__ARRIVAL_CHECKER_HPP_
