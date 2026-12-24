// Copyright 2021 Tier IV, Inc. All rights reserved.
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

#include "freespace_planning_algorithms/rrtstar.h" 

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include "builtin_interfaces.h"

using namespace migration_utils;
using namespace transform_frame_ac;

namespace
{

rrtstar_core::Pose poseMsgToPose(const AC_ROS::geometry_msgs::msg::Pose & pose_msg)
{
  return rrtstar_core::Pose{
    pose_msg.position.x, pose_msg.position.y, tf2::getYaw(pose_msg.orientation)};
}

}  // namespace

namespace freespace_planning_algorithms
{
using AC_ROS::builtin_interfaces::msg::Time;

RRTStar::RRTStar(
  const PlannerCommonParam & planner_common_param, const VehicleShape & original_vehicle_shape,
  const RRTStarParam & rrtstar_param)
: AbstractPlanningAlgorithm(
    planner_common_param,
    VehicleShape(
      original_vehicle_shape.length + 2 * rrtstar_param.margin,
      original_vehicle_shape.width + 2 * rrtstar_param.margin,
      original_vehicle_shape.base2back + rrtstar_param.margin)),
  rrtstar_param_(rrtstar_param),
  original_vehicle_shape_(original_vehicle_shape)
{
  if (rrtstar_param_.margin <= 0) {
    throw std::invalid_argument("rrt's collision margin must be greater than 0");
  }
  if (planner_common_param_.maximum_turning_radius != planner_common_param.minimum_turning_radius) {
    throw std::invalid_argument("Currently supports only single radius in rrtstar.");
  }
}

MakePlaneStatus RRTStar::makePlan(
  const AC_ROS::geometry_msgs::msg::Pose & start_pose, const AC_ROS::geometry_msgs::msg::Pose & goal_pose,
  [[maybe_unused]] bool use_back)
{
  const Time begin = migration_utils::getTimeStampNow();

  start_pose_ = global2local(costmap_, start_pose);
  goal_pose_ = global2local(costmap_, goal_pose);

  const auto is_obstacle_free = [&](const rrtstar_core::Pose & pose) {
    const int index_x = pose.x / costmap_.info.resolution;
    const int index_y = pose.y / costmap_.info.resolution;
    const int index_theta = discretizeAngle(pose.yaw, planner_common_param_.theta_size);
    return !detectCollision(IndexXYT{index_x, index_y, index_theta});
  };

  const rrtstar_core::Pose lo{0, 0, 0};
  const rrtstar_core::Pose hi{
    costmap_.info.resolution * costmap_.info.width, costmap_.info.resolution * costmap_.info.height,
    M_PI};
  const double radius = planner_common_param_.minimum_turning_radius;
  const auto cspace = rrtstar_core::CSpace(lo, hi, radius, is_obstacle_free);
  const auto x_start = poseMsgToPose(start_pose_);
  const auto x_goal = poseMsgToPose(goal_pose_);

  if (!is_obstacle_free(x_start)) {
    std::cout << "start is obstacle" << std::endl;
    return MakePlaneStatus::FAILURE;
  }

  if (!is_obstacle_free(x_goal)) {
    std::cout << "goal is obstacle" << std::endl;
    return MakePlaneStatus::FAILURE;
  }

  const bool is_informed = rrtstar_param_.use_informed_sampling;  // always better
  const double collision_check_resolution = rrtstar_param_.margin * 2;
  auto algo = rrtstar_core::RRTStar(
    x_start, x_goal, rrtstar_param_.neighbor_radius, collision_check_resolution, is_informed,
    cspace);
  while (true) {
    const Time now = migration_utils::getTimeStampNow();
    const double msec = migration_utils::getSecFromDuration(migration_utils::getDuration(now,begin)) * 1000.0;

    if (msec > planner_common_param_.time_limit) {
      // break regardless of solution find or not
      break;
    }

    if (algo.isSolutionFound()) {
      if (!rrtstar_param_.enable_update) {
        break;
      } else {
        if (msec > rrtstar_param_.max_planning_time) {
          break;
        }
      }
    }

    algo.extend();
  }

  if (!algo.isSolutionFound()) {
    std::cout << "Failed to find path" << std::endl;
    return MakePlaneStatus::FAILURE;
  }
  const auto waypoints = algo.sampleSolutionWaypoints();
  setRRTPath(waypoints);
  return MakePlaneStatus::SUCCESS;
}

bool RRTStar::hasObstacleOnTrajectory(const AC_ROS::geometry_msgs::msg::PoseArray & trajectory) const
{
  for (const auto & pose : trajectory.poses) {
    const auto pose_local = global2local(costmap_, pose);
    const auto base_index = pose2index(costmap_, pose_local, planner_common_param_.theta_size);

    if (detectCollision(base_index)) {
      return true;
    }
  }
  return false;
}

void RRTStar::setRRTPath(const std::vector<rrtstar_core::Pose> & waypoints)
{
  AC_ROS::std_msgs::msg::Header header;
  header.stamp = migration_utils::getTimeStampNow();
  header.frame_id = costmap_.header.frame_id;

  waypoints_.header = header;
  waypoints_.waypoints.clear();

  for (size_t i = 0; i < waypoints.size(); ++i) {
    auto & pt = waypoints.at(i);
    AC_ROS::geometry_msgs::msg::Pose pose_local;
    pose_local.position.x = pt.x;
    pose_local.position.y = pt.y;
    pose_local.position.z = goal_pose_.position.z;
    tf2::Quaternion quat;
    quat.setRPY(0, 0, pt.yaw);
    // tf2::convert(quat, pose_local.orientation);
    pose_local.orientation = tf2::toMsg(quat);

    AC_ROS::geometry_msgs::msg::PoseStamped pose;
    pose.pose = local2global(costmap_, pose_local);
    pose.header = header;
    PlannerWaypoint pw;
    if (i == 0) {
      const auto & pt_now = waypoints.at(i);
      const auto & pt_next = waypoints.at(i + 1);
      const double inner_product =
        cos(pt_now.yaw) * (pt_next.x - pt_now.x) + sin(pt_now.yaw) * (pt_next.y - pt_now.y);
      pw.is_back = (inner_product < 0.0);
    }
    else{ 
      const auto & pt_pre = waypoints.at(i - 1);
      const auto & pt_now = waypoints.at(i);
      const double inner_product =
        cos(pt_pre.yaw) * (pt_now.x - pt_pre.x) + sin(pt_pre.yaw) * (pt_now.y - pt_pre.y);
      pw.is_back = !(inner_product > 0.0); 
    }
    pw.pose = pose;
    waypoints_.waypoints.push_back(pw);
  }
}

}  // namespace freespace_planning_algorithms
