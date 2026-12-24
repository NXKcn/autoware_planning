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
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#include "scenario_selectorBase.h"

#include "tier4_planning_msgs.h"
#include "autoware_auto_planning_msgs.h"
#include "autoware_auto_mapping_msgs.h"
#include "autoware_planning_msgs.h"
#include "nav_msgs.h"
#include "geometry_msgs.h"
#include "std_msgs.h"
#include "kq_msgs.h"

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRules.h>
#include <route_handler/route_handler.h>
#include <lanelet2_extension/utility/utilities.h>

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <deque>
#include <memory>
#include <string>
#include <iostream>

using namespace acfw::rte;
using namespace migration_utils;
using namespace transform_frame_ac;

using AC_ROS::geometry_msgs::msg::Pose;

// using AC_ROS::kq_msgs::msg::PoseInMap;
using AC_ROS::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::geometry_msgs::msg::PoseStamped;

#define PARKING_MERGE_LD 1
#define LD_MERGE_PARKING 2
#define ON_PARKING_TRAJECTORY 2
#define ON_LD_TRAJECTORY 1
#define ScenarioSelector "planning__scenario_selector"

enum class MergeStateEnum {
    DEFAULT_VALUE,
    PARKING2LD_LD,        // freespace场景，只发LD轨迹
    PARKING2LD_MERGE,     // 出freespace场景，发拼接轨迹
    LD2PARKING_MERGE,     // 从LD到freespace场景，发拼接轨迹
    GOAL1ERRORSTATE_LD,   // freespace 起点不是goal1时，无法拼接
    LDPARKING_PARKING,    // LD 与 Parking轨迹都有，进入freespace后只需要发Parking轨迹
    PARKING_PARKING,      // 只有parking轨迹，在freespace中，只发parking轨迹
    LD_LD,                // 只有LD轨迹，只发LD轨迹
};

namespace planning
{
namespace scenario_selector
{

class Scenario_selector : public Scenario_selectorBase
{
public:
    using Scenario_selectorBase::Scenario_selectorBase;

    ~Scenario_selector() noexcept = default;

    bool init() noexcept override;

    void onMap(const std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> msg);
    void onRoute(const std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::LaneletRoute> msg);
    void onOdom(const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg);
    void onParkingState(const std::shared_ptr<AC_ROS::std_msgs::msg::Bool> msg);
  
    bool isDataReady();
    void onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle);
    void onLaneDrivingTrajectory(
      const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> msg);
    void onParkingTrajectory(const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> msg);
    void publishTrajectory(const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> msg);
  
    void updateCurrentScenario();
    std::string selectScenarioByPosition();
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> getScenarioTrajectory(
      const std::string & scenario);
    
    bool initTimer(const int &period_ms, const int &delay);
    void mergeTrajmain();
    void getMergedTraj(int8_t direction, std::shared_ptr<Trajectory> merged_traj_ptr);
    size_t onwhichTrajectory(int direction);
    bool parkingEndisGoal2();
    bool parkingStartisGoal1();
    void pubGoal1();
    bool isInLaneGenId(const std::shared_ptr<lanelet::LaneletMap>& lanelet_map_ptr,
      const AC_ROS::geometry_msgs::msg::Pose & current_pos, lanelet::ConstLanelets & current_lanelets);
private:
    services::Timer timer_;

    bool recved_goal2_ = false;

    MergeStateEnum merge_state_ = MergeStateEnum::DEFAULT_VALUE;
    MergeStateEnum pre_merge_state_ = MergeStateEnum::DEFAULT_VALUE;
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> lane_driving_trajectory_;
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> parking_trajectory_;
    std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::LaneletRoute> route_;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> current_pose_;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::TwistStamped> twist_;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> goal2_pose_;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> goal1_pose_;

    std::string current_scenario_;
    std::deque<std::shared_ptr<AC_ROS::geometry_msgs::msg::TwistStamped>> twist_buffer_;

    std::shared_ptr<lanelet::LaneletMap> lanelet_map_ptr_;
    std::shared_ptr<lanelet::routing::RoutingGraph> routing_graph_ptr_;
    std::shared_ptr<lanelet::traffic_rules::TrafficRules> traffic_rules_ptr_;
    std::shared_ptr<route_handler::RouteHandler> route_handler_;

    // Parameters
    double update_rate_;
    double th_max_message_delay_sec_;
    double th_arrived_distance_m_;
    double th_stopped_time_sec_;
    double th_stopped_velocity_mps_;
    bool is_parking_completed_;
    double dist_to_goal_temp_;
    double th_connection_point_velocity_;

    void mergeTrajectory();
    void parking2LD();
    void LD2Parking();
    void changeScenario();
    std::shared_ptr<Trajectory> merged_traj_ptr_;
    bool recv_new_goal1_;

    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_SCENARIO_SELECTOR()
};


}
}