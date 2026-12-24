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
#include "time_utils/time_utils.h"
#include <memory>

using namespace migration_utils;
using namespace AC_ROS::visualization_msgs::msg;
using namespace AC_ROS::tier4_planning_msgs::msg;

namespace surround_obstacle_checker
{

using motion_utils::createStopVirtualWallMarker;
using tier4_autoware_utils::appendMarkerArray;
using tier4_autoware_utils::calcOffsetPose;
using tier4_autoware_utils::createDefaultMarker;
using tier4_autoware_utils::createMarkerColor;
using tier4_autoware_utils::createMarkerScale;
using tier4_autoware_utils::createPoint;

bool SurroundObstacleCheckerDebugNode::pushPose(
  const AC_ROS::geometry_msgs::msg::Pose & pose, const PoseType & type)
{
  switch (type) {
    case PoseType::NoStart:
      stop_pose_ptr_ = std::make_shared<AC_ROS::geometry_msgs::msg::Pose>(pose);
      return true;
    default:
      return false;
  }
}

bool SurroundObstacleCheckerDebugNode::pushObstaclePoint(
  const AC_ROS::geometry_msgs::msg::Point & obstacle_point, const PointType & type)
{
  switch (type) {
    case PointType::NoStart:
      stop_obstacle_point_ptr_ = std::make_shared<AC_ROS::geometry_msgs::msg::Point>(obstacle_point);
      return true;
    default:
      return false;
  }
}

void SurroundObstacleCheckerDebugNode::publishFootprints()
{
  /* publish vehicle footprint polygon */
  auto footprint = boostPolygonToPolygonStamped(ego_polygon_, self_pose_.position.z);
  m_footprint_pubProvider.sendEvent(&footprint);

  /* publish vehicle footprint polygon with offset */
  const auto polygon_with_offset =
    createSelfPolygonWithOffset(ego_polygon_, surround_check_distance_);
  auto footprint_with_offset =
    boostPolygonToPolygonStamped(polygon_with_offset, self_pose_.position.z);
  m_footprint_offset_pubProvider.sendEvent(&footprint_with_offset);

  /* publish vehicle footprint polygon with recover offset */
  const auto polygon_with_recover_offset =
    createSelfPolygonWithOffset(ego_polygon_, surround_check_recover_distance_);
  auto footprint_with_recover_offset =
    boostPolygonToPolygonStamped(polygon_with_recover_offset, self_pose_.position.z);
  m_footprint_recover_offset_pubProvider.sendEvent(&footprint_with_recover_offset);
}

void SurroundObstacleCheckerDebugNode::publish()
{
  /* publish virtual_wall marker for rviz */
  auto virtual_wall_msg = makeVirtualWallMarker();
  m_virtual_wall_pubProvider.sendEvent(&virtual_wall_msg);

  /* publish debug marker for rviz */
  auto visualization_msg = makeVisualizationMarker();
  m_marker_pubProvider.sendEvent(&visualization_msg);

  /* publish stop reason for autoware api */
  auto stop_reason_msg = makeStopReasonArray();
  m_stop_reasons_pubProvider.sendEvent(&stop_reason_msg);

  /* reset variables */
  stop_pose_ptr_ = nullptr;
  stop_obstacle_point_ptr_ = nullptr;
}

MarkerArray SurroundObstacleCheckerDebugNode::makeVirtualWallMarker()
{
  AC_ROS::visualization_msgs::msg::MarkerArray msg;
  auto current_time = getTimeStampNow();

  // visualize stop line
  if (stop_pose_ptr_ != nullptr) {
    const auto p = calcOffsetPose(*stop_pose_ptr_, base_link2front_, 0.0, 0.0);
    const auto markers = createStopVirtualWallMarker(p, "surround obstacle", current_time, 0);
    appendMarkerArray(markers, &msg);
  }
  MarkerArray ret;
  ret.markers = std::move(msg.markers);
  return ret;
}

MarkerArray SurroundObstacleCheckerDebugNode::makeVisualizationMarker()
{
  MarkerArray msg;
  auto current_time = getTimeStampNow();

  // visualize surround object
  if (stop_obstacle_point_ptr_ != nullptr) {
    auto marker = createDefaultMarker(
      "map", current_time, "no_start_obstacle_text", 0, Marker_Constants::TEXT_VIEW_FACING,
      createMarkerScale(0.0, 0.0, 1.0), createMarkerColor(1.0, 1.0, 1.0, 0.999));
    marker.pose.position = *stop_obstacle_point_ptr_;
    marker.pose.position.z += 2.0;  // add half of the heights of obj roughly
    marker.text = "!";
    msg.markers.push_back(marker);
  }

  return msg;
}

StopReasonArray SurroundObstacleCheckerDebugNode::makeStopReasonArray()
{
  // create header
  AC_ROS::std_msgs::msg::Header header;
  header.frame_id = "map";
  header.stamp = getTimeStampNow();

  // create stop reason stamped
  StopReason stop_reason_msg;
  stop_reason_msg.reason = StopReason_Constants::SURROUND_OBSTACLE_CHECK;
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

Polygon2d SurroundObstacleCheckerDebugNode::createSelfPolygonWithOffset(
  const Polygon2d & base_polygon, const double & offset)
{
  typedef double coordinate_type;
  const double buffer_distance = offset;
  const int points_per_circle = 36;
  boost::geometry::strategy::buffer::distance_symmetric<coordinate_type> distance_strategy(
    buffer_distance);
  boost::geometry::strategy::buffer::join_round join_strategy(points_per_circle);
  boost::geometry::strategy::buffer::end_round end_strategy(points_per_circle);
  boost::geometry::strategy::buffer::point_circle circle_strategy(points_per_circle);
  boost::geometry::strategy::buffer::side_straight side_strategy;
  boost::geometry::model::multi_polygon<Polygon2d> result;
  // Create the buffer of a multi polygon
  boost::geometry::buffer(
    base_polygon, result, distance_strategy, side_strategy, join_strategy, end_strategy,
    circle_strategy);
  return result.front();
}

PolygonStamped SurroundObstacleCheckerDebugNode::boostPolygonToPolygonStamped(
  const Polygon2d & boost_polygon, const double & z)
{
  PolygonStamped polygon_stamped;
  polygon_stamped.header.frame_id = "base_link";
  polygon_stamped.header.stamp = getTimeStampNow();

  for (auto const & p : boost_polygon.outer()) {
    AC_ROS::geometry_msgs::msg::Point32 gp;
    gp.x = p.x();
    gp.y = p.y();
    gp.z = z;
    polygon_stamped.polygon.points.push_back(gp);
  }

  return polygon_stamped;
}

}  // namespace surround_obstacle_checker
