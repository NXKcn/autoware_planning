// Copyright 2019 Autoware Foundation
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

#ifndef LANELET2_PLUGINS__DEFAULT_PLANNER_HPP_
#define LANELET2_PLUGINS__DEFAULT_PLANNER_HPP_

#include <route_handler/route_handler.h>

#include "autoware_auto_mapping_msgs.h"
#include "autoware_planning_msgs.h"
#include "geometry_msgs.h"
#include "visualization_msgs.h"

#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <lanelet2_core/LaneletMap.h>

#include <memory>
#include <vector>
namespace planning
{
namespace mission_planner
{

class DefaultPlanner
{
public:
  using RoutePoints = std::vector<AC_ROS::geometry_msgs::msg::Pose>;
  using LaneletRoute = AC_ROS::autoware_planning_msgs::msg::LaneletRoute;
  using HADMapBin = AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin;
  using MarkerArray = AC_ROS::visualization_msgs::msg::MarkerArray;

  void initialize();
  void initialize(const HADMapBin* msg);
  bool ready() const;
  LaneletRoute plan(const RoutePoints & points,bool isParking = false);
  MarkerArray visualize(const LaneletRoute & route) const;
  lanelet::LaneletMapPtr getLaneletPtr() const;
  void map_callback(const HADMapBin* msg);
  
private:
  using RouteSections = std::vector<AC_ROS::autoware_planning_msgs::msg::LaneletSegment>;
  using Pose = AC_ROS::geometry_msgs::msg::Pose;
  bool is_graph_ready_;
  lanelet::LaneletMapPtr lanelet_map_ptr_;
  lanelet::routing::RoutingGraphPtr routing_graph_ptr_;
  lanelet::traffic_rules::TrafficRulesPtr traffic_rules_ptr_;
  lanelet::ConstLanelets road_lanelets_;
  lanelet::ConstLanelets shoulder_lanelets_;
  route_handler::RouteHandler route_handler_;

  bool is_goal_valid(const AC_ROS::geometry_msgs::msg::Pose & goal) const;
  Pose refine_goal_height(const Pose & goal, const RouteSections & route_sections);
};

}  // namespace mission_planner::lanelet2
}
#endif  // LANELET2_PLUGINS__DEFAULT_PLANNER_HPP_
