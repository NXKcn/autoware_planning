// Copyright 2020 Tier IV, Inc.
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

#include <motion_utils/trajectory/trajectory.h>
#include <scene_module/stop_line/scene.h>
#include <utilization/arc_lane_util.h>
#include <utilization/util.h>

#include <algorithm>
#include <vector>

namespace behavior_velocity_planner
{
namespace bg = boost::geometry;

StopLineModule::StopLineModule(
  const int64_t module_id, const size_t lane_id, const lanelet::ConstLineString3d & stop_line,
  const PlannerParam & planner_param)
: SceneModuleInterface(module_id),
  lane_id_(lane_id),
  stop_line_(stop_line),
  state_(State::APPROACH)
{
  planner_param_ = planner_param;
}

bool StopLineModule::modifyPathVelocity(PathWithLaneId * path, StopReason * stop_reason)
{
  debug_data_ = DebugData();
  if (path->points.empty()) return true;
  const auto base_link2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;
  debug_data_.base_link2front = base_link2front;
  first_stop_path_point_index_ = static_cast<int>(path->points.size()) - 1;
  *stop_reason = planning_utils::initializeStopReason(AC_ROS::tier4_planning_msgs::msg::StopReason_Constants::STOP_LINE);

  const LineString2d stop_line = planning_utils::extendLine(
    stop_line_[0], stop_line_[1], planner_data_->stop_line_extend_length);

  // Calculate stop pose and insert index
  const auto stop_point = arc_lane_utils::createTargetPoint(
    *path, stop_line, lane_id_, planner_param_.stop_margin,
    planner_data_->vehicle_info_.max_longitudinal_offset_m);

  // If no collision found, do nothing
  if (!stop_point) {
    DebugLogThrottle(5000, "[stop_line_module]: is no collision");
    return true;
  }

  const auto stop_point_idx = stop_point->first;
  auto stop_pose = stop_point->second;

  /**
   * @brief : calculate signed arc length consider stop margin from stop line
   *
   * |----------------------------|
   * s---ego----------x--|--------g
   */
  const size_t stop_line_seg_idx = planning_utils::calcSegmentIndexFromPointIndex(
    path->points, stop_pose.position, stop_point_idx);
  const size_t current_seg_idx = findEgoSegmentIndex(path->points);
  const double signed_arc_dist_to_stop_point = motion_utils::calcSignedArcLength(
    path->points, planner_data_->current_pose.pose.position, current_seg_idx, stop_pose.position,
    stop_line_seg_idx);
  switch (state_) {
    case State::APPROACH: {
      // Insert stop pose
      planning_utils::insertStopPoint(stop_pose.position, stop_line_seg_idx, *path);

      // Update first stop index
      first_stop_path_point_index_ = static_cast<int>(stop_point_idx);
      debug_data_.stop_pose = stop_pose;

      // Get stop point and stop factor
      {
        AC_ROS::tier4_planning_msgs::msg::StopFactor stop_factor;
        stop_factor.stop_pose = stop_pose;
        stop_factor.stop_factor_points.push_back(getCenterOfStopLine(stop_line_));
        planning_utils::appendStopReason(stop_factor, stop_reason);
      }

      // Move to stopped state if stopped
      if (
        signed_arc_dist_to_stop_point < planner_param_.hold_stop_margin_distance &&
        planner_data_->isVehicleStopped()) {
        InfoLog("[stop_line_module]: APPROACH -> STOPPED");

        state_ = State::STOPPED;
        stopped_time_ = std::make_shared<const AC_ROS::builtin_interfaces::msg::Time>(migration_utils::getTimeStampNow());

        if (signed_arc_dist_to_stop_point < -planner_param_.hold_stop_margin_distance) {
          ErrorLog("[stop_line_module]: Failed to stop near stop line but ego stopped. Change state to STOPPED");
        }
      }

      break;
    }

    case State::STOPPED: {
      // Change state after vehicle departure
      const auto stopped_pose = motion_utils::calcLongitudinalOffsetPose(
        path->points, planner_data_->current_pose.pose.position, 0.0);

      if (!stopped_pose) {
        break;
      }

      SegmentIndexWithPose ego_pos_on_path;
      ego_pos_on_path.pose = stopped_pose.get();
      ego_pos_on_path.index = findEgoSegmentIndex(path->points);

      // Insert stop pose
      planning_utils::insertStopPoint(ego_pos_on_path.pose.position, ego_pos_on_path.index, *path);

      debug_data_.stop_pose = stop_pose;

      // Get stop point and stop factor
      {
        AC_ROS::tier4_planning_msgs::msg::StopFactor stop_factor;
        stop_factor.stop_pose = ego_pos_on_path.pose;
        stop_factor.stop_factor_points.push_back(getCenterOfStopLine(stop_line_));
        planning_utils::appendStopReason(stop_factor, stop_reason);
      }

      const auto elapsed_time = (migration_utils::getTimeStampNow().sec - stopped_time_->sec);

      if (planner_param_.stop_duration_sec < elapsed_time) {
        InfoLog("[stop_line_module]: STOPPED -> START");
        state_ = State::START;
      }

      break;
    }

    case State::START: {
      // Initialize if vehicle is far from stop_line
      if (planner_param_.use_initialization_stop_line_state) {
        if (signed_arc_dist_to_stop_point > planner_param_.hold_stop_margin_distance) {
          InfoLog("[stop_line_module]: START -> APPROACH");
          state_ = State::APPROACH;
        }
      }

      break;
    }
  }

  return true;
}

AC_ROS::geometry_msgs::msg::Point StopLineModule::getCenterOfStopLine(
  const lanelet::ConstLineString3d & stop_line)
{
  AC_ROS::geometry_msgs::msg::Point center_point;
  center_point.x = (stop_line[0].x() + stop_line[1].x()) / 2.0;
  center_point.y = (stop_line[0].y() + stop_line[1].y()) / 2.0;
  center_point.z = (stop_line[0].z() + stop_line[1].z()) / 2.0;
  return center_point;
}
}  // namespace behavior_velocity_planner
