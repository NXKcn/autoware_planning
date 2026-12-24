// Copyright 2025 AutoCore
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

#pragma once

#include "mission_plannerBase.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include "goal_pose_visualizer.h"
#include "mission_planner/arrival_checker.h"
#include "default_planner.h"

#include "autoware_planning_msgs.h"
#include "geometry_msgs.h"
#include "visualization_msgs.h"
#include "tier4_planning_msgs.h"

#include <route_handler/route_handler.h>

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_routing/RoutingCost.h>

#include <lanelet2_extension/utility/message_conversion.h>
#include <lanelet2_extension/utility/utilities.h>
#include <lanelet2_extension/utility/query.h>

#include <memory>
#include <string>
#include <vector>
#include <iostream>

#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include <vehicle_info_util/vehicle_info_util.h>

// #include <motion_utils/trajectory/tmp_conversion.h>
// #include <motion_utils/trajectory/trajectory.h>

using namespace acfw::rte;
using namespace migration_utils;
using namespace transform_frame_ac;

namespace planning
{
namespace mission_planner
{
using PoseStamped = AC_ROS::geometry_msgs::msg::PoseStamped;
using Pose = AC_ROS::geometry_msgs::msg::Pose;
using MarkerArray = AC_ROS::visualization_msgs::msg::MarkerArray;
using Odometry = AC_ROS::nav_msgs::msg::Odometry;
using HADMapBin = AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin;

using LaneletRoute = AC_ROS::autoware_planning_msgs::msg::LaneletRoute;
using RouteState = AC_ROS::autoware_adapi_v1_msgs::msg::RouteState;

using RoutePoints = std::vector<AC_ROS::geometry_msgs::msg::Pose>;
using AC_ROS::tier4_planning_msgs::msg::Scenario;
using Float = AC_ROS::std_msgs::msg::Float64;
using tier4_autoware_utils::LinearRing2d;
using vehicle_info_util::VehicleInfoUtil;
using tier4_autoware_utils::Point2d;

class Mission_planner : public Mission_plannerBase
{
public:
    using Mission_plannerBase::Mission_plannerBase;

    ~Mission_planner() noexcept = default;

    bool init() noexcept override;
    bool debug_button_ = true; 

private:
    ArrivalChecker arrival_checker_;
	GoalPoseVisualizer* goal_pose_visualizer_ = nullptr;
    std::shared_ptr<planning::mission_planner::DefaultPlanner> planner_;
    std::string map_frame_ = "map"; 
    PoseStamped transform_pose(const PoseStamped & input);
    vehicle_info_util::VehicleInfo vehicle_info_;
	std::shared_ptr<Odometry> odometry_;

    std::vector<double> forward_arrival_params;
    std::vector<double> backward_arrival_params;
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> current_scenario_trajectory_;

	void change_route();
	void change_route(const LaneletRoute & route);

    std::shared_ptr<Scenario> current_scenario_;
    int autoware_state_;
    double init_offset_;
    bool recv_goal2_ = false;
    bool recv_route_ = false;
    std::shared_ptr<PoseStamped> goal2_ptr_;
    void on_goal2(const std::shared_ptr<PoseStamped>);
    void on_goal1(const std::shared_ptr<PoseStamped>);
    double calcDistance_(
        const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & current_scenario_trajectory_,
        const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg,
        const AC_ROS::geometry_msgs::msg::PoseStamped & goal,
        const std::vector<double> & arrival_params,bool is_driving_forward);
    void on_route(const std::shared_ptr<LaneletRoute>);
    void on_uniform_compaction(const AC_ROS::std_msgs::msg::Float64* msg);

	RouteState state_;
	void change_state(std::uint16_t state_);
    // std::shared_ptr<lanelet::LaneletMap> lanelet_map_ptr_;
    Pose change_goal_to_centerline(const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr, Pose goal);
    std::shared_ptr<lanelet::ConstPolygon3d> findNearestParkingLot(const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
        const lanelet::BasicPoint2d & current_position);
    bool isInLane(const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
        const AC_ROS::geometry_msgs::msg::Point & current_pos); 
    bool isInParkingLot(const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
        const AC_ROS::geometry_msgs::msg::Pose & current_pose);
    Pose change_goal_to_centerline_with_init_offset(
        const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr, Pose goal, double init_offset);
    SOA_CALLBACK_DECLARE_FOR_MISSION_PLANNER()
};


}
}