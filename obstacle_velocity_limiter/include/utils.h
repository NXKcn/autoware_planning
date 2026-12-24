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

#ifndef OBSTACLE_VELOCITY_LIMITER__UTILS_H_
#define OBSTACLE_VELOCITY_LIMITER__UTILS_H_

#include "common_structs.h"
#include "motion_utils/motion_utils.h"
#include "tier4_autoware_utils/tier4_autoware_utils.h"

#include "autoware_perception_msgs.h"
#include "autoware_auto_perception_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "geometry_msgs.h"
#include "visualization_msgs.h"
#include "visualization_msgs/msg/marker_array.h"

#include <optional>
#include <string>
#include <vector>

namespace wch_design
{
namespace planning
{
namespace velocity_limiter_utils
{
  using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification;

  bool isVehicle(const uint8_t label);

  AC_ROS::visualization_msgs::msg::Marker getObjectMarker(
    const AC_ROS::geometry_msgs::msg::Pose & obstacle_pose, size_t idx, const std::string & ns,
    const double r, const double g, const double b);

  boost::optional<AC_ROS::geometry_msgs::msg::Pose> calcForwardPose(
    const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj, const size_t start_idx,
    const double target_length);

  boost::optional<AC_ROS::geometry_msgs::msg::Pose> getCurrentObjectPoseFromPredictedPath(
    const AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath & predicted_path,
    const AC_ROS::builtin_interfaces::msg::Time & obj_base_time, const AC_ROS::builtin_interfaces::msg::Time & current_time);

  boost::optional<AC_ROS::geometry_msgs::msg::Pose> getCurrentObjectPoseFromPredictedPaths(
    const std::vector<AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath> & predicted_paths,
    const AC_ROS::builtin_interfaces::msg::Time & obj_base_time, const AC_ROS::builtin_interfaces::msg::Time & current_time);

  AC_ROS::geometry_msgs::msg::PoseStamped getCurrentObjectPose(
    const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & predicted_object,
    const AC_ROS::std_msgs::msg::Header & obj_header, const AC_ROS::builtin_interfaces::msg::Time & current_time,
    const bool use_prediction);

  boost::optional<TargetObstacle> getClosestStopObstacle(
    const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & traj,
    const std::vector<TargetObstacle> & target_obstacles);

  std::string toHexString(const AC_ROS::unique_identifier_msgs::msg::UUID & id);

  template <class T>
  size_t getIdxWithLongitudinalOffset(
    const T & points, const double longitudinal_offset, boost::optional<size_t> start_idx)
  {
    if (points.empty()) {
      throw std::logic_error("points is empty.");
    }

    if (start_idx) {
      if (/* start_idx.get() < 0 || */ points.size() <= start_idx.get()) {
        throw std::out_of_range("start_idx is out of range.");
      }
    } else {
      if (longitudinal_offset > 0) {
        start_idx = 0;
      } else {
        start_idx = points.size() - 1;
      }
    }

    double sum_length = 0.0;
    if (longitudinal_offset > 0) {
      for (size_t i = start_idx.get(); i < points.size() - 1; ++i) {
        const double segment_length =
          tier4_autoware_utils::calcDistance2d(points.at(i), points.at(i + 1));
        sum_length += segment_length;
        if (sum_length >= longitudinal_offset) {
          const double back_length = sum_length - longitudinal_offset;
          const double front_length = segment_length - back_length;
          if (front_length < back_length) {
            return i;
          } else {
            return i + 1;
          }
        }
      }
      return points.size() - 1;
    }

    for (size_t i = start_idx.get(); i > 0; --i) {
      const double segment_length =
        tier4_autoware_utils::calcDistance2d(points.at(i - 1), points.at(i));
      sum_length += segment_length;
      if (sum_length >= -longitudinal_offset) {
        const double back_length = sum_length + longitudinal_offset;
        const double front_length = segment_length - back_length;
        if (front_length < back_length) {
          return i;
        } else {
          return i - 1;
        }
      }
    }
    return 0;
  }
} // namespace obstacle_crui_se_utils

}  // namespace planning
}  // namespace wch_design

#endif  // OBSTACLE_VELOCITY_LIMITER__UTILS_H_