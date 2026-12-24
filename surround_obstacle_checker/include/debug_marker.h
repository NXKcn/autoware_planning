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

#ifndef SURROUND_OBSTACLE_CHECKER__DEBUG_MARKER_HPP_
#define SURROUND_OBSTACLE_CHECKER__DEBUG_MARKER_HPP_

#include <acfw/rte/comm/SOAService.h>
#include "acfw/rte/exec/Runnable.h"

#include <geometry_msgs_ros2_event.h>
#include <tier4_planning_msgs_ros2_event.h>
#include <visualization_msgs_ros2_event.h>

#include <boost/geometry.hpp>

#include <memory>
#include <string>

using namespace acfw::rte;
namespace surround_obstacle_checker
{

using ACRT::geometry_msgs::msg::PolygonStamped;
using AC_ROS::tier4_planning_msgs::msg::StopFactor;
using AC_ROS::tier4_planning_msgs::msg::StopReason;
using ACRT::tier4_planning_msgs::msg::StopReasonArray;
using AC_ROS::visualization_msgs::msg::Marker;
using ACRT::visualization_msgs::msg::MarkerArray;

namespace bg = boost::geometry;
using Point2d = bg::model::d2::point_xy<double>;
using Polygon2d = bg::model::polygon<Point2d>;

enum class PoseType : int8_t { NoStart = 0 };
enum class PointType : int8_t { NoStart = 0 };

class SurroundObstacleCheckerDebugNode : public exec::Module
{
public:

  bool startup() {return true;}
  
  explicit SurroundObstacleCheckerDebugNode(
    exec::Runnable& r, const Polygon2d & ego_polygon, const double base_link2front,
    const double & surround_check_distance, const double & surround_check_recover_distance,
    const AC_ROS::geometry_msgs::msg::Pose & self_pose) : 
    Module(r), ego_polygon_(ego_polygon), base_link2front_(base_link2front), 
    surround_check_distance_(surround_check_distance), surround_check_recover_distance_(surround_check_recover_distance),
    self_pose_(self_pose){}

  bool pushPose(const AC_ROS::geometry_msgs::msg::Pose & pose, const PoseType & type);
  bool pushObstaclePoint(const AC_ROS::geometry_msgs::msg::Point & obstacle_point, const PointType & type);
  void publish();
  void publishFootprints();

  //It will be called when the body context is initialized
  bool initVirtualWallPub(const char* spec)
  {
    auto res = m_virtual_wall_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_virtual_wall_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&SurroundObstacleCheckerDebugNode::onVirtualWallPubState, *this));
      m_virtual_wall_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

  //It will be called when the body context is initialized
  bool initMarkerPub(const char* spec)
  {
    auto res = m_marker_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_marker_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&SurroundObstacleCheckerDebugNode::onMarkerPubState, *this));
      m_marker_pubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

  //It will be called when the body context is initialized
  bool initFootprintRecoverOffsetPub(const char* spec)
  {
    auto res = m_footprint_recover_offset_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_footprint_recover_offset_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&SurroundObstacleCheckerDebugNode::onFootprintRecoverOffsetPubState, *this));
      m_footprint_recover_offset_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

  //It will be called when the body context is initialized
  bool initFootprintOffsetPub(const char* spec)
  {
    auto res = m_footprint_offset_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_footprint_offset_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&SurroundObstacleCheckerDebugNode::onFootprintOffsetPubState, *this));
      m_footprint_offset_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

  //It will be called when the body context is initialized
  bool initFootprintPub(const char* spec)
  {
    auto res = m_footprint_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_footprint_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&SurroundObstacleCheckerDebugNode::onFootprintPubState, *this));
      m_footprint_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

  //It will be called when the body context is initialized
  bool initStopReasonsPub(const char* spec)
  {
    auto res = m_stop_reasons_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_stop_reasons_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&SurroundObstacleCheckerDebugNode::onStopReasonsPubState, *this));
      m_stop_reasons_pubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

private:

  //It will be called when the state of the service is changed
  void onVirtualWallPubState(const core::ContextInfo&, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
  }

  //It will be called when the state of the service is changed
  void onMarkerPubState(const core::ContextInfo&, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
  }

  //It will be called when the state of the service is changed
  void onFootprintRecoverOffsetPubState(const core::ContextInfo&, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PolygonStamped is called with state = %d.", static_cast<int>(state));
  }

  //It will be called when the state of the service is changed
  void onFootprintOffsetPubState(const core::ContextInfo&, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PolygonStamped is called with state = %d.", static_cast<int>(state));
  }

  //It will be called when the state of the service is changed
  void onFootprintPubState(const core::ContextInfo&, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider ACRT::geometry_msgs::msg::PolygonStamped is called with state = %d.", static_cast<int>(state));
  }

  //It will be called when the state of the service is changed
  void onStopReasonsPubState(const core::ContextInfo&, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::StopReasonArray is called with state = %d.", static_cast<int>(state));
  }

  comm::SOAService<ACRT::tier4_planning_msgs::msg::StopReasonArrayProvider> m_stop_reasons_pubProvider;
  comm::SOAService<ACRT::geometry_msgs::msg::PolygonStampedProvider> m_footprint_pubProvider;
  comm::SOAService<ACRT::geometry_msgs::msg::PolygonStampedProvider> m_footprint_offset_pubProvider;
  comm::SOAService<ACRT::geometry_msgs::msg::PolygonStampedProvider> m_footprint_recover_offset_pubProvider;
  comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_marker_pubProvider;
  comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_virtual_wall_pubProvider;

  Polygon2d ego_polygon_;
  double base_link2front_;
  double surround_check_distance_;
  double surround_check_recover_distance_;
  AC_ROS::geometry_msgs::msg::Pose self_pose_;

  MarkerArray makeVirtualWallMarker();
  MarkerArray makeVisualizationMarker();
  StopReasonArray makeStopReasonArray();

  Polygon2d createSelfPolygonWithOffset(const Polygon2d & base_polygon, const double & offset);
  PolygonStamped boostPolygonToPolygonStamped(const Polygon2d & boost_polygon, const double & z);

  std::shared_ptr<AC_ROS::geometry_msgs::msg::Point> stop_obstacle_point_ptr_;
  std::shared_ptr<AC_ROS::geometry_msgs::msg::Pose> stop_pose_ptr_;

};
}  // namespace surround_obstacle_checker
#endif  // SURROUND_OBSTACLE_CHECKER__DEBUG_MARKER_HPP_
