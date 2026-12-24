// Copyright 2023 TIER IV, Inc.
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

#include "autoware/path_smoother/replan_checker.h"

#include "autoware/motion_utils/trajectory/trajectory.h"
#include "autoware/path_smoother/utils/trajectory_utils.h"
#include "autoware_utils/geometry/geometry.h"
// #include "autoware_utils/ros/update_param.h"

#include <memory>
#include <vector>

namespace autoware::path_smoother
{
ReplanChecker::ReplanChecker(CSClient& cs_cli_,const EgoNearestParam & ego_nearest_param)
: ego_nearest_param_(ego_nearest_param)
{
  enable_ = cs_cli_.get({PathSmoother, "replan_enable"});
  max_path_shape_around_ego_lat_dist_ = cs_cli_.get({PathSmoother, "replan_max_path_shape_around_ego_lat_dist"});
  max_path_shape_forward_lat_dist_ = cs_cli_.get({PathSmoother, "replan_max_path_shape_forward_lat_dist"});
  max_path_shape_forward_lon_dist_ = cs_cli_.get({PathSmoother, "replan_max_path_shape_forward_lon_dist"});
  max_ego_moving_dist_ = cs_cli_.get({PathSmoother, "replan_max_ego_moving_dist"});
  max_goal_moving_dist_ = cs_cli_.get({PathSmoother, "replan_max_goal_moving_dist"});
  max_delta_time_sec_ = cs_cli_.get({PathSmoother, "replan_max_delta_time_sec"});
}

void ReplanChecker::onParam(const CSValue& changedValue)
{
  if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_enable"){
      bool get_value_ = changedValue.getBool(enable_);
  }
  else if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_max_path_shape_around_ego_lat_dist"){
      bool get_value_ = changedValue.getDouble(max_path_shape_around_ego_lat_dist_);
  }
  else if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_max_path_shape_forward_lat_dist"){
      bool get_value_ = changedValue.getDouble(max_path_shape_forward_lat_dist_);
  }
  else if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_max_path_shape_forward_lon_dist"){
      bool get_value_ = changedValue.getDouble(max_path_shape_forward_lon_dist_);
  }
  else if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_max_ego_moving_dist"){
      bool get_value_ = changedValue.getDouble(max_ego_moving_dist_);
  }
  else if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_max_goal_moving_dist"){
      bool get_value_ = changedValue.getDouble(max_goal_moving_dist_);
  }
  else if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "replan_max_delta_time_sec"){
      bool get_value_ = changedValue.getDouble(max_delta_time_sec_);
  }
}

bool ReplanChecker::isResetRequired(const PlannerData & planner_data) const
{
  const auto & p = planner_data;

  const bool reset_required = [&]() {
    // guard for invalid variables
    if (!prev_traj_points_ptr_ || !prev_ego_pose_ptr_) {
      return true;
    }
    const auto & prev_traj_points = *prev_traj_points_ptr_;

    // path shape changes
    if (isPathAroundEgoChanged(planner_data, prev_traj_points)) {
      InfoLog("Replan with resetting optimization since path shape around ego changed.");
      return true;
    }

    // path goal changes
    if (isPathGoalChanged(planner_data, prev_traj_points)) {
      InfoLog("Replan with resetting optimization since path goal changed.");
      return true;
    }

    // ego pose is lost or new ego pose is designated in simulation
    const double delta_dist =
      autoware_utils::calc_distance2d(p.ego_pose, prev_ego_pose_ptr_->position);
    if (max_ego_moving_dist_ < delta_dist) {
      InfoLog("Replan with resetting optimization since current ego pose is far from previous ego pose.");
      return true;
    }

    return false;
  }();

  return reset_required;
}

bool ReplanChecker::isReplanRequired(
  const PlannerData & planner_data, const Time & current_time) const
{
  if (!enable_) return true;

  // guard for invalid variables
  if (!prev_replanned_time_ptr_ || !prev_traj_points_ptr_) return true;
  const auto & prev_traj_points = *prev_traj_points_ptr_;

  // time elapses
  const double delta_time_sec = migration_utils::getSecFromDuration(migration_utils::getDuration(current_time,*prev_replanned_time_ptr_));
  if (max_delta_time_sec_ < delta_time_sec) return true;

  // path shape changes
  if (isPathForwardChanged(planner_data, prev_traj_points)) {
    InfoLog("Replan since path forward shape changed.");
    return true;
  }

  return false;
}

void ReplanChecker::updateData(
  const PlannerData & planner_data, const bool is_replan_required,
  const Time & current_time)
{
  const auto & p = planner_data;

  // update previous information required in this function
  prev_traj_points_ptr_ = std::make_shared<std::vector<TrajectoryPoint>>(p.traj_points);
  prev_ego_pose_ptr_ = std::make_shared<AC_ROS::geometry_msgs::msg::Pose>(p.ego_pose);

  // update previous information required in this function
  if (is_replan_required) {
    prev_replanned_time_ptr_ = std::make_shared<Time>(current_time);
  }
}

bool ReplanChecker::isPathAroundEgoChanged(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // calculate ego's lateral offset to previous trajectory points
  const auto prev_ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(prev_traj_points, p.ego_pose, ego_nearest_param_);
  const double prev_ego_lat_offset = autoware::motion_utils::calcLateralOffset(
    prev_traj_points, p.ego_pose.position, prev_ego_seg_idx);

  // calculate ego's lateral offset to current trajectory points
  const auto ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(p.traj_points, p.ego_pose, ego_nearest_param_);
  const double ego_lat_offset =
    autoware::motion_utils::calcLateralOffset(p.traj_points, p.ego_pose.position, ego_seg_idx);

  const double diff_ego_lat_offset = prev_ego_lat_offset - ego_lat_offset;
  if (std::abs(diff_ego_lat_offset) < max_path_shape_around_ego_lat_dist_) {
    return false;
  }

  return true;
}

bool ReplanChecker::isPathForwardChanged(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // calculate forward point of previous trajectory points
  const size_t prev_ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(prev_traj_points, p.ego_pose, ego_nearest_param_);

  // check if distance is larger than the threshold
  constexpr double lon_dist_interval = 10.0;
  for (double lon_dist = lon_dist_interval; lon_dist <= max_path_shape_forward_lon_dist_;
       lon_dist += lon_dist_interval) {
    const auto prev_forward_point = autoware::motion_utils::calcLongitudinalOffsetPoint(
      prev_traj_points, prev_ego_seg_idx, lon_dist);
    if (!prev_forward_point) {
      continue;
    }

    // calculate lateral offset of current trajectory points to prev forward point
    const auto forward_seg_idx =
      autoware::motion_utils::findNearestSegmentIndex(p.traj_points, *prev_forward_point);
    const double forward_lat_offset = autoware::motion_utils::calcLateralOffset(
      p.traj_points, *prev_forward_point, forward_seg_idx);
    if (max_path_shape_forward_lat_dist_ < std::abs(forward_lat_offset)) {
      return true;
    }
  }

  return false;
}

bool ReplanChecker::isPathGoalChanged(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // check if the vehicle is stopping
  constexpr double min_vel = 1e-3;
  if (min_vel < std::abs(p.ego_vel)) {
    return false;
  }

  const double goal_moving_dist =
    autoware_utils::calc_distance2d(p.traj_points.back(), prev_traj_points.back());
  if (goal_moving_dist < max_goal_moving_dist_) {
    return false;
  }

  return true;
}
}  // namespace autoware::path_smoother
