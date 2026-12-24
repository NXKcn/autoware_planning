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

#include "debug_marker.h"

#include <motion_utils/motion_utils.h>
#include <tier4_autoware_utils/tier4_autoware_utils.h>

#include <memory>
#include <vector>
#include "time_utils/time_utils.h"

using motion_utils::createDeletedSlowDownVirtualWallMarker;
using motion_utils::createDeletedStopVirtualWallMarker;
using motion_utils::createSlowDownVirtualWallMarker;
using motion_utils::createStopVirtualWallMarker;
using tier4_autoware_utils::appendMarkerArray;
using tier4_autoware_utils::calcOffsetPose;
using tier4_autoware_utils::createDefaultMarker;
using tier4_autoware_utils::createMarkerColor;
using tier4_autoware_utils::createMarkerScale;
using tier4_autoware_utils::createPoint;

using namespace migration_utils;

namespace motion_planning
{

bool ObstacleStopPlannerDebugNode::startup()
{
  DebugLogOnce("ObstacleStopPlannerDebugNode::startup()");
  return true;
}

bool ObstacleStopPlannerDebugNode::pushPolygon(
  const std::vector<cv::Point2d> & polygon, const double z, const PolygonType & type)
{
  std::vector<Eigen::Vector3d> eigen_polygon;
  for (const auto & point : polygon) {
    Eigen::Vector3d eigen_point;
    eigen_point << point.x, point.y, z;
    eigen_polygon.push_back(eigen_point);
  }
  return pushPolygon(eigen_polygon, type);
}

bool ObstacleStopPlannerDebugNode::pushPolygon(
  const std::vector<Eigen::Vector3d> & polygon, const PolygonType & type)
{
  switch (type) {
    case PolygonType::Vehicle:
      if (!polygon.empty()) {
        vehicle_polygons_.push_back(polygon);
      }
      return true;
    case PolygonType::Collision:
      if (!polygon.empty()) {
        collision_polygons_.push_back(polygon);
      }
      return true;
    case PolygonType::SlowDownRange:
      if (!polygon.empty()) {
        slow_down_range_polygons_.push_back(polygon);
      }
      return true;
    case PolygonType::SlowDown:
      if (!polygon.empty()) {
        slow_down_polygons_.push_back(polygon);
      }
      return true;
    default:
      return false;
  }
}

bool ObstacleStopPlannerDebugNode::pushPose(const Pose & pose, const PoseType & type)
{
  switch (type) {
    case PoseType::Stop:
      stop_pose_ptr_ = std::make_shared<Pose>(pose);
      return true;
    case PoseType::TargetStop:
      target_stop_pose_ptr_ = std::make_shared<Pose>(pose);
      return true;
    case PoseType::SlowDownStart:
      slow_down_start_pose_ptr_ = std::make_shared<Pose>(pose);
      return true;
    case PoseType::SlowDownEnd:
      slow_down_end_pose_ptr_ = std::make_shared<Pose>(pose);
      return true;
    default:
      return false;
  }
}

bool ObstacleStopPlannerDebugNode::pushObstaclePoint(
  const Point & obstacle_point, const PointType & type)
{
  switch (type) {
    case PointType::Stop:
      stop_obstacle_point_ptr_ = std::make_shared<Point>(obstacle_point);
      return true;
    case PointType::SlowDown:
      slow_down_obstacle_point_ptr_ = std::make_shared<Point>(obstacle_point);
      return true;
    default:
      return false;
  }
}

bool ObstacleStopPlannerDebugNode::pushObstaclePoint(
  const pcl::PointXYZ & obstacle_point, const PointType & type)
{
  Point ros_point;
  ros_point.x = obstacle_point.x;
  ros_point.y = obstacle_point.y;
  ros_point.z = obstacle_point.z;
  return pushObstaclePoint(ros_point, type);
}

void ObstacleStopPlannerDebugNode::publish()
{
  /* publish debug marker for rviz */
  auto virtual_wall_msg = makeVirtualWallMarker();
  m_virtual_wall_pubProvider.sendEvent(&virtual_wall_msg);

  /* publish debug marker for rviz */
  auto visualization_msg = makeVisualizationMarker();
  m_debug_marker_array_pubProvider.sendEvent(&visualization_msg);

  /* publish stop reason for autoware api */
  auto stop_reason_msg = makeStopReasonArray();
  m_stop_reasons_pubProvider.sendEvent(&stop_reason_msg);

  // publish debug values
  Float32MultiArrayStamped debug_msg{};
  debug_msg.stamp = getTimeStampNow();
  for (auto & v : debug_values_.getValues()) {
    debug_msg.data.push_back(v);
  }
  m_obstacle_stop_debug_values_pubProvider.sendEvent(&debug_msg);

  /* reset variables */
  vehicle_polygons_.clear();
  collision_polygons_.clear();
  slow_down_range_polygons_.clear();
  slow_down_polygons_.clear();
  stop_pose_ptr_ = nullptr;
  slow_down_start_pose_ptr_ = nullptr;
  slow_down_end_pose_ptr_ = nullptr;
  stop_obstacle_point_ptr_ = nullptr;
  slow_down_obstacle_point_ptr_ = nullptr;
}

MarkerArray ObstacleStopPlannerDebugNode::makeVirtualWallMarker()
{
  AC_ROS::visualization_msgs::msg::MarkerArray msg;
  auto current_time = getTimeStampNow();

  if (stop_pose_ptr_ != nullptr) {
    const auto p = calcOffsetPose(*stop_pose_ptr_, base_link2front_, 0.0, 0.0);
    const auto markers = createStopVirtualWallMarker(p, "obstacle on the path wch", current_time, 0);
    appendMarkerArray(markers, &msg);
  } else {
    const auto markers = createDeletedStopVirtualWallMarker(current_time, 0);
    appendMarkerArray(markers, &msg);
  }

  if (slow_down_start_pose_ptr_ != nullptr && stop_pose_ptr_ == nullptr) {
    const auto p = calcOffsetPose(*slow_down_start_pose_ptr_, base_link2front_, 0.0, 0.0);

    {
      const auto markers =
        createSlowDownVirtualWallMarker(p, "obstacle beside the path", current_time, 0);
      appendMarkerArray(markers, &msg);
    }

    {
      auto markers = createSlowDownVirtualWallMarker(p, "slow down\nstart", current_time, 1);
      markers.markers.front().ns = "slow_down_start_virtual_wall";
      markers.markers.back().ns = "slow_down_start_factor_text";
      appendMarkerArray(markers, &msg);
    }
  } else {
    const auto markers = createDeletedSlowDownVirtualWallMarker(current_time, 0);
    appendMarkerArray(markers, &msg);
  }

  if (slow_down_end_pose_ptr_ != nullptr && stop_pose_ptr_ == nullptr) {
    const auto p = calcOffsetPose(*slow_down_end_pose_ptr_, base_link2front_, 0.0, 0.0);
    auto markers = createSlowDownVirtualWallMarker(p, "slow down\nend", current_time, 2);
    markers.markers.front().ns = "slow_down_end_virtual_wall";
    markers.markers.back().ns = "slow_down_end_factor_text";
    appendMarkerArray(markers, &msg);
  }

  MarkerArray acos_msg;
  acos_msg.markers = std::move(msg.markers);
  return acos_msg;
}

MarkerArray ObstacleStopPlannerDebugNode::makeVisualizationMarker()
{
  using namespace AC_ROS::visualization_msgs::msg;
  AC_ROS::visualization_msgs::msg::MarkerArray msg;
  auto current_time = getTimeStampNow();
  // polygon
  if (!vehicle_polygons_.empty()) {
    auto marker = createDefaultMarker(
      "map", current_time, "detection_polygons", 0, Marker_Constants::LINE_LIST,
      createMarkerScale(0.01, 0.0, 0.0), createMarkerColor(0.0, 1.0, 0.0, 0.999));

    for (size_t i = 0; i < vehicle_polygons_.size(); ++i) {
      for (size_t j = 0; j < vehicle_polygons_.at(i).size(); ++j) {
        {
          const auto & p = vehicle_polygons_.at(i).at(j);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
        if (j + 1 == vehicle_polygons_.at(i).size()) {
          const auto & p = vehicle_polygons_.at(i).at(0);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        } else {
          const auto & p = vehicle_polygons_.at(i).at(j + 1);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
      }
    }
    msg.markers.push_back(marker);
  }

  if (!collision_polygons_.empty()) {
    auto marker = createDefaultMarker(
      "map", current_time, "collision_polygons", 0, Marker_Constants::LINE_LIST,
      createMarkerScale(0.1, 0.0, 0.0), createMarkerColor(1.0, 0.0, 0.0, 0.999));

    for (size_t i = 0; i < collision_polygons_.size(); ++i) {
      for (size_t j = 0; j < collision_polygons_.at(i).size(); ++j) {
        {
          const auto & p = collision_polygons_.at(i).at(j);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
        if (j + 1 == collision_polygons_.at(i).size()) {
          const auto & p = collision_polygons_.at(i).at(0);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        } else {
          const auto & p = collision_polygons_.at(i).at(j + 1);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
      }
    }
    msg.markers.push_back(marker);
  }

  if (!slow_down_range_polygons_.empty()) {
    auto marker = createDefaultMarker(
      "map", current_time, "slow_down_detection_polygons", 0, Marker_Constants::LINE_LIST,
      createMarkerScale(0.01, 0.0, 0.0), createMarkerColor(0.0, 1.0, 0.0, 0.999));

    for (size_t i = 0; i < slow_down_range_polygons_.size(); ++i) {
      for (size_t j = 0; j < slow_down_range_polygons_.at(i).size(); ++j) {
        {
          const auto & p = slow_down_range_polygons_.at(i).at(j);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
        if (j + 1 == slow_down_range_polygons_.at(i).size()) {
          const auto & p = slow_down_range_polygons_.at(i).at(0);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        } else {
          const auto & p = slow_down_range_polygons_.at(i).at(j + 1);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
      }
    }
    msg.markers.push_back(marker);
  }

  if (!slow_down_polygons_.empty()) {
    auto marker = createDefaultMarker(
      "map", current_time, "slow_down_polygons", 0, Marker_Constants::LINE_LIST,
      createMarkerScale(0.05, 0.0, 0.0), createMarkerColor(1.0, 1.0, 0.0, 0.999));

    for (size_t i = 0; i < slow_down_polygons_.size(); ++i) {
      for (size_t j = 0; j < slow_down_polygons_.at(i).size(); ++j) {
        {
          const auto & p = slow_down_polygons_.at(i).at(j);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
        if (j + 1 == slow_down_polygons_.at(i).size()) {
          const auto & p = slow_down_polygons_.at(i).at(0);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        } else {
          const auto & p = slow_down_polygons_.at(i).at(j + 1);
          marker.points.push_back(createPoint(p.x(), p.y(), p.z()));
        }
      }
    }
    msg.markers.push_back(marker);
  }

  if (target_stop_pose_ptr_ != nullptr) {
    const auto p = calcOffsetPose(*target_stop_pose_ptr_, base_link2front_, 0.0, 0.0);
    const auto markers =
      createStopVirtualWallMarker(p, "obstacle_stop_target_stop_line", current_time, 0);
    appendMarkerArray(markers, &msg);
  } else {
    const auto markers = createDeletedStopVirtualWallMarker(current_time, 0);
    appendMarkerArray(markers, &msg);
  }

  if (stop_obstacle_point_ptr_ != nullptr) {
    auto marker = createDefaultMarker(
      "map", current_time, "stop_obstacle_point", 0, Marker_Constants::SPHERE,
      createMarkerScale(0.5, 0.5, 0.5), createMarkerColor(1.0, 0.0, 0.0, 0.999));
    marker.pose.position = *stop_obstacle_point_ptr_;
    msg.markers.push_back(marker);
  }

  if (stop_obstacle_point_ptr_ != nullptr) {
    auto marker = createDefaultMarker(
      "map", current_time, "stop_obstacle_text", 0, Marker_Constants::TEXT_VIEW_FACING,
      createMarkerScale(0.0, 0.0, 1.0), createMarkerColor(1.0, 1.0, 1.0, 0.999));
    marker.pose.position = *stop_obstacle_point_ptr_;
    marker.pose.position.z += 2.0;
    marker.text = "!";
    msg.markers.push_back(marker);
  }

  if (slow_down_obstacle_point_ptr_ != nullptr) {
    auto marker = createDefaultMarker(
      "map", current_time, "slow_down_obstacle_point", 0, Marker_Constants::SPHERE,
      createMarkerScale(0.25, 0.25, 0.25), createMarkerColor(1.0, 0.0, 0.0, 0.999));
    marker.pose.position = *slow_down_obstacle_point_ptr_;
    msg.markers.push_back(marker);
  }

  if (slow_down_obstacle_point_ptr_ != nullptr) {
    auto marker = createDefaultMarker(
      "map", current_time, "slow_down_obstacle_text", 0, Marker_Constants::TEXT_VIEW_FACING,
      createMarkerScale(0.0, 0.0, 1.0), createMarkerColor(1.0, 1.0, 1.0, 0.999));
    marker.pose.position = *slow_down_obstacle_point_ptr_;
    marker.pose.position.z += 2.0;
    marker.text = "!";
    msg.markers.push_back(marker);
  }

  MarkerArray acos_msg;
  acos_msg.markers = std::move(msg.markers);
  return acos_msg;
}

StopReasonArray ObstacleStopPlannerDebugNode::makeStopReasonArray()
{
  // create header
  Header header;
  header.frame_id = "map";
  header.stamp = getTimeStampNow();

  // create stop reason stamped
  StopReason stop_reason_msg;
  stop_reason_msg.reason = AC_ROS::tier4_planning_msgs::msg::StopReason_Constants::OBSTACLE_STOP;
  StopFactor stop_factor;

  if (stop_pose_ptr_ != nullptr) {
    stop_factor.stop_pose = *stop_pose_ptr_;
    if (stop_obstacle_point_ptr_ != nullptr) {
      stop_factor.stop_factor_points.emplace_back(*stop_obstacle_point_ptr_);
    }
    stop_reason_msg.stop_factors.emplace_back(stop_factor);
  }

  // create stop reason array
  StopReasonArray stop_reason_array;
  stop_reason_array.header = header;
  stop_reason_array.stop_reasons.emplace_back(stop_reason_msg);
  return stop_reason_array;
}

}  // namespace motion_planning
