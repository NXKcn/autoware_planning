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

#include "utilization/debug.h"

#include "scene_module/no_stopping_area/scene_no_stopping_area.h"
#include "utilization/util.h"

#include <motion_utils/motion_utils.h>

// #ifdef ROS_DISTRO_GALACTIC
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
// #else
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
// #endif
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <string>
#include <vector>

using namespace transform_frame_ac;
namespace behavior_velocity_planner
{
namespace
{
const double marker_lifetime = 0.2;
using DebugData = NoStoppingAreaModule::DebugData;
using tier4_autoware_utils::appendMarkerArray;
using tier4_autoware_utils::createDefaultMarker;
using tier4_autoware_utils::createMarkerColor;
using tier4_autoware_utils::createMarkerScale;

lanelet::BasicPoint3d getCentroidPoint(const lanelet::BasicPolygon3d & poly)
{
  lanelet::BasicPoint3d p_sum{0.0, 0.0, 0.0};
  for (const auto & p : poly) {
    p_sum += p;
  }
  return p_sum / poly.size();
}

AC_ROS::geometry_msgs::msg::Point toPointMsg(const lanelet::BasicPoint3d & point)
{
  AC_ROS::geometry_msgs::msg::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = point.z();
  return msg;
}

AC_ROS::visualization_msgs::msg::MarkerArray createLaneletInfoMarkerArray(
  const lanelet::autoware::NoStoppingArea & no_stopping_area_reg_elem, const AC_ROS::builtin_interfaces::msg::Time & now)
{
  AC_ROS::visualization_msgs::msg::MarkerArray msg;

  // ID
  {
    auto marker = createDefaultMarker(
      "map", now, "no_stopping_area_id", no_stopping_area_reg_elem.id(),
      AC_ROS::visualization_msgs::msg::Marker_Constants::TEXT_VIEW_FACING, createMarkerScale(0.0, 0.0, 1.0),
      createMarkerColor(1.0, 1.0, 1.0, 0.999));
    marker.lifetime = migration_utils::getDurationFromSec(marker_lifetime);

    for (const auto & detection_area : no_stopping_area_reg_elem.noStoppingAreas()) {
      const auto poly = detection_area.basicPolygon();

      marker.pose.position = toPointMsg(poly.front());
      marker.pose.position.z += 2.0;
      marker.text = std::to_string(no_stopping_area_reg_elem.id());

      msg.markers.push_back(marker);
    }
  }

  // Polygon
  {
    auto marker = createDefaultMarker(
      "map", now, "no_stopping_area_polygon", no_stopping_area_reg_elem.id(),
      AC_ROS::visualization_msgs::msg::Marker_Constants::LINE_LIST, createMarkerScale(0.1, 0.0, 0.0),
      createMarkerColor(0.1, 0.1, 1.0, 0.500));
    marker.lifetime = migration_utils::getDurationFromSec(marker_lifetime);

    for (const auto & no_stopping_area : no_stopping_area_reg_elem.noStoppingAreas()) {
      const auto poly = no_stopping_area.basicPolygon();

      for (size_t i = 0; i < poly.size(); ++i) {
        const auto idx_front = i;
        const auto idx_back = (i == poly.size() - 1) ? 0 : i + 1;

        const auto & p_front = poly.at(idx_front);
        const auto & p_back = poly.at(idx_back);

        marker.points.push_back(toPointMsg(p_front));
        marker.points.push_back(toPointMsg(p_back));
      }
    }
    msg.markers.push_back(marker);
  }

  const auto & stop_line = no_stopping_area_reg_elem.stopLine();
  // Polygon to StopLine
  if (stop_line) {
    const auto stop_line_center_point =
      (stop_line.value().front().basicPoint() + stop_line.value().back().basicPoint()) / 2;
    auto marker = createDefaultMarker(
      "map", now, "no_stopping_area_correspondence", no_stopping_area_reg_elem.id(),
      AC_ROS::visualization_msgs::msg::Marker_Constants::LINE_STRIP, createMarkerScale(0.1, 0.0, 0.0),
      createMarkerColor(0.1, 0.1, 1.0, 0.500));
    marker.lifetime = migration_utils::getDurationFromSec(marker_lifetime);
    for (const auto & detection_area : no_stopping_area_reg_elem.noStoppingAreas()) {
      const auto poly = detection_area.basicPolygon();
      const auto centroid_point = getCentroidPoint(poly);
      for (size_t i = 0; i < poly.size(); ++i) {
        marker.points.push_back(toPointMsg(centroid_point));
        marker.points.push_back(toPointMsg(stop_line_center_point));
      }
    }
    msg.markers.push_back(marker);
  }

  return msg;
}
}  // namespace

AC_ROS::visualization_msgs::msg::MarkerArray NoStoppingAreaModule::createDebugMarkerArray()
{
  AC_ROS::visualization_msgs::msg::MarkerArray debug_marker_array;
  const auto now = migration_utils::getTimeStampNow();

  appendMarkerArray(
    createLaneletInfoMarkerArray(no_stopping_area_reg_elem_, now), &debug_marker_array, now);

  if (!debug_data_.stuck_points.empty()) {
    appendMarkerArray(
      debug::createPointsMarkerArray(
        debug_data_.stuck_points, "stuck_points", module_id_, now, 0.3, 0.3, 0.3, 1.0, 1.0, 0.0),
      &debug_marker_array, now);
  }
  if (!debug_data_.stuck_vehicle_detect_area.points.empty()) {
    appendMarkerArray(
      debug::createPolygonMarkerArray(
        debug_data_.stuck_vehicle_detect_area, "stuck_vehicle_detect_area", module_id_, now, 0.1,
        0.1, 0.1, 1.0, 1.0, 0.0),
      &debug_marker_array, now);
  }
  if (!debug_data_.stop_line_detect_area.points.empty()) {
    appendMarkerArray(
      debug::createPolygonMarkerArray(
        debug_data_.stop_line_detect_area, "stop_line_detect_area", module_id_, now, 0.1, 0.1, 0.1,
        1.0, 1.0, 0.0),
      &debug_marker_array, now);
  }
  return debug_marker_array;
}

AC_ROS::visualization_msgs::msg::MarkerArray NoStoppingAreaModule::createVirtualWallMarkerArray()
{
  AC_ROS::visualization_msgs::msg::MarkerArray wall_marker;
  const auto now = migration_utils::getTimeStampNow();

  auto id = module_id_;
  for (const auto & p : debug_data_.stop_poses) {
    const auto p_front =
      tier4_autoware_utils::calcOffsetPose(p, debug_data_.base_link2front, 0.0, 0.0);
    appendMarkerArray(
      motion_utils::createStopVirtualWallMarker(p_front, "no_stopping_area", now, id++),
      &wall_marker, now);
  }
  return wall_marker;
}
}  // namespace behavior_velocity_planner
