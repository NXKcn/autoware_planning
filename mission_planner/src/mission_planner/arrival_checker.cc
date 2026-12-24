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
#include "mission_planner/arrival_checker.h"
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include "transform_frame_ac/tf2/utils.h"

#include <memory>

using namespace acfw::rte;
using namespace transform_frame_ac;

namespace planning
{
namespace mission_planner
{
ArrivalChecker::ArrivalChecker(){
  goal_pose_ = nullptr;
  stop_point_pose_ = nullptr;
}

void ArrivalChecker::reset_goal()
{
  // Disable checking until the modified goal is received.
  goal_pose_.reset();
}

// TODO(Takagi, Isamu): remove when modified goal is always published
void ArrivalChecker::reset_goal(const AC_ROS::geometry_msgs::msg::PoseStamped & goal)
{
  const auto pose = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
  *pose = goal;
  goal_pose_ = pose;
}

bool ArrivalChecker::is_arrived(const AC_ROS::geometry_msgs::msg::PoseStamped & pose,
  const std::optional<double> &distance_override = std::nullopt) const
{
  
  // std::cout << "stop_point_pose_: " << stop_point_pose_.get() << std::endl;
  acfw::cs::client::CSValue csValue1 = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_arrival_check_distance"});
  distance_ = csValue1;
  const double distance = distance_override.has_value()
                               ? distance_override.value()
                               : distance_;
  // std::cout << "distance: " << distance << std::endl;
  // Check if the modified goal is received.
  if (goal_pose_ == nullptr) {
    return false;
  }
  const auto & goal = *goal_pose_;

  // Check frame_id.
  if (goal.header.frame_id != pose.header.frame_id) {
    return false;
  }

  // Check distance.
    if (distance < tier4_autoware_utils::calcDistance2d(pose, goal)) {
    // std::cout << "distance too far" << std::endl;
    return false;
  }

  // Check angle.
  const double yaw_pose = tf2::getYaw(pose.pose.orientation);
  const double yaw_goal = tf2::getYaw(goal.pose.orientation);
  const double yaw_diff = tier4_autoware_utils::normalizeRadian(yaw_pose - yaw_goal);
  acfw::cs::client::CSValue csValue2 = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_arrival_check_angle_deg"});
  angle_ = csValue2;
  // if (tier4_autoware_utils::deg2rad(angle_) < std::fabs(yaw_diff)) {
  if (angle_ < std::fabs(yaw_diff)) {
    // std::cout << "angle too far" << std::endl;
    return false;
  }
  const bool stopped = vehicle_stop_checker_->stopChecker_.isVehicleStopped(duration_);
  //std::cout << "stopped: " << stopped << std::endl;
  // Check vehicle stopped.
  return stopped;
}

bool ArrivalChecker::is_lift_arrived(const AC_ROS::geometry_msgs::msg::PoseStamped &pose,
      const std::optional<double> &lift_distance_override = std::nullopt) const
{
  // Check distance.
  acfw::cs::client::CSValue csValue3 = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_default_arrival_check_lift_distance"});
  lift_distance_ = csValue3;
  
  // Check if the modified goal is received.
  // std::cout << "stop_point_pose_: " << stop_point_pose_.get() << std::endl;
  const double lift_distance = lift_distance_override.has_value()
                               ? lift_distance_override.value()
                               : lift_distance_;
  // std::cout << "lift_distance: " << lift_distance << std::endl;

  if (stop_point_pose_ == nullptr)
  {
    return false;
  }
  const auto &goal = *stop_point_pose_;

  // Check frame id.
  if (goal.header.frame_id != pose.header.frame_id)
  {
    return false;
  }

  if (lift_distance < tier4_autoware_utils::calcDistance2d(pose, goal))
  {
    return false;
  }

  // Check angle.
  const double yaw_pose = tf2::getYaw(pose.pose.orientation);
  const double yaw_goal = tf2::getYaw(goal.pose.orientation);
  const double yaw_diff = tier4_autoware_utils::normalizeRadian(yaw_pose - yaw_goal);
  acfw::cs::client::CSValue csValue4 = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_arrival_check_angle_deg"});
  angle_ = csValue4;
  // if (tier4_autoware_utils::deg2rad(angle_) < std::fabs(yaw_diff))
  if (angle_ < std::fabs(yaw_diff))
  {
    return false;
  }

  // Check vehicle stopped.
  // acfw::cs::client::CSValue csValue5 = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_arrival_check_duration"});
  // duration_ = csValue5;
  // return vehicle_stop_checker_->stopChecker_.isVehicleStopped(duration_);
  return true;
} 

}  // namespace mission_planner
}