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
#include "costmap_generatorBase.h"

#include "costmap_generator/objects_to_costmap.h"
#include "costmap_generator/points_to_costmap.h"

#include <opencv2/opencv.hpp>
#include <grid_map_acos/GridMapAcosConverter.h>
#include <grid_map_acos/grid_map_acos.h>
#include <lanelet2_extension/utility/message_conversion.h>

#include "autoware_auto_mapping_msgs.h"
#include "autoware_auto_perception_msgs.h"
#include "tier4_planning_msgs.h"

#include "grid_map_msgs.h"
// #include <message_filters/subscriber.h>
// #include <message_filters/time_synchronizer.h>

#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include "time_utils/time_utils.h"
#include "route_handler/route_handler.h"
#include "scenario_selector.h"
#include "kq_msgs.h"

#include <memory>
#include <string>
#include <vector>
#include <iostream>

using namespace acfw::rte;
using namespace migration_utils;
using namespace transform_frame_ac;

namespace planning
{
namespace costmap_generator
{
#define PARAM "planning__costmap_generator"

class Costmap_generator : public Costmap_generatorBase
{
public:
    using Costmap_generatorBase::Costmap_generatorBase;

    ~Costmap_generator() noexcept = default;

    bool init() noexcept override;
    bool initTimer(const int &period_ms, const int &delay);
private:
    services::Timer timer_;

    bool use_objects_;
    bool use_points_;
    bool use_wayarea_;
    bool use_parkinglot_;

    lanelet::LaneletMapPtr lanelet_map_;
    std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> objects_;
    std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> points_;

    std::shared_ptr<lanelet::LaneletMap> lanelet_map_ptr_;
    std::shared_ptr<lanelet::routing::RoutingGraph> routing_graph_ptr_;
    std::shared_ptr<lanelet::traffic_rules::TrafficRules> traffic_rules_ptr_;
    std::shared_ptr<route_handler::RouteHandler> route_handler_;

    std::string costmap_frame_;
    std::string vehicle_frame_;
    std::string map_frame_;

    double update_rate_;
    bool activate_by_scenario_;

    double grid_min_value_;
    double grid_max_value_;
    double grid_resolution_;
    double grid_length_x_;
    double grid_length_y_;
    double grid_position_x_;
    double grid_position_y_;

    double maximum_lidar_height_thres_;
    double minimum_lidar_height_thres_;

    double expand_polygon_size_;
    int size_of_expansion_kernel_;

    grid_map::GridMap costmap_;

    std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> self_pose_;
    
    std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> primitives_points_;
    std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> primitives_parkingspace_points_;

    PointsToCostmap points2costmap_;
    ObjectsToCostmap objects2costmap_;

    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> goal_;
    bool recv_goal_ = false;
    std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> goal2_;
    bool recv_goal2_ = false;

    bool is_in_lane_ = false;

    std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::Scenario> scenario_;
    
    struct LayerName
    {
        static constexpr const char * objects = "objects";
        static constexpr const char * points = "points";
        static constexpr const char * primitives = "primitives";
        static constexpr const char * combined = "combined";
    };

    /// \brief wait for lanelet2 map to load and build routing graph
    void initLaneletMap();

    /// \brief callback for loading lanelet2 map
    void onLaneletMapBin(const std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> msg);

    /// \brief callback for DynamicObjectArray
    /// \param[in] in_objects input DynamicObjectArray usually from prediction or perception
    /// component
    void onObjects(const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> msg);

    /// \brief callback for sensor_msgs::PointCloud2
    /// \param[in] in_points input sensor_msgs::PointCloud2. Assuming ground-filtered pointcloud
    /// by default
    void onPoints(const std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> msg);

    void onScenario(const std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::Scenario> msg);

    void onOdometry(const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg);

    void onGoal(const std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> msg);

    void onGoal2(const std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> msg);

    bool isInLane(const std::shared_ptr<lanelet::LaneletMap> & lanelet_map, 
                  const AC_ROS::geometry_msgs::msg::Point & current_pose);

    void onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle);

    bool isActive();

    /// \brief initialize gridmap parameters based on rosparam
    void initGridmap();

    /// \brief publish ros msg: grid_map::GridMap, and nav_msgs::OccupancyGrid
    /// \param[in] gridmap with calculated cost
    void publishCostmap(const grid_map::GridMap & costmap);

    /// \brief set area_points from lanelet polygons
    /// \param [in] input lanelet_map
    /// \param [out] calculated area_points of lanelet polygons
    void loadRoadAreasFromLaneletMap(
        const lanelet::LaneletMapPtr lanelet_map,
        std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> * area_points);

    /// \brief set area_points from parking-area polygons
    /// \param [in] input lanelet_map
    /// \param [out] calculated area_points of lanelet polygons
    void loadParkingAreasFromLaneletMap(
        const lanelet::LaneletMapPtr lanelet_map,
        std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> * area_points);

    /// \brief set area_points from parking-space polygons
    /// \param [in] input lanelet_map
    /// \param [out] calculated area_points of lanelet polygons
    void loadParkingSpaceFromLaneletMap(
        const lanelet::LaneletMapPtr lanelet_map,
        std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> * area_points);

    /// \brief calculate cost from pointcloud data
    /// \param[in] in_points: subscribed pointcloud data
    grid_map::Matrix generatePointsCostmap(
        const std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> & in_points);

    /// \brief calculate cost from DynamicObjectArray
    /// \param[in] in_objects: subscribed DynamicObjectArray
    grid_map::Matrix generateObjectsCostmap(
        const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> in_objects);

    /// \brief calculate cost from lanelet2 map
    grid_map::Matrix generatePrimitivesCostmap();

    /// \brief calculate cost for final output
    grid_map::Matrix generateCombinedCostmap();
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_COSTMAP_GENERATOR()
};


}
}