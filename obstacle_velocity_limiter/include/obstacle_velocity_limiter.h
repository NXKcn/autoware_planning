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

#include "common_structs.h"
#include "obstacle_velocity_limiterBase.h"
#include "obstacles.h"
#include "parameters.h"
#include "types.h"
#include "utils.h"

#include <motion_utils/trajectory/trajectory.h>
// #include <motion_utils/trajecotry/tmp_conversion.h>
#include <tier4_autoware_utils/ros/self_pose_listener.h>
#include <tier4_autoware_utils/ros/transform_listener.h>
#include <transform_frame_ac/tf2_acos/transform_listener.h>
#include <vehicle_info_util/vehicle_info.h>

#include <autoware_auto_mapping_msgs.h>
#include <autoware_auto_perception_msgs.h>
#include <autoware_auto_planning_msgs.h>
#include <geometry_msgs.h>
#include <nav_msgs.h>
#include <std_msgs/msg/int64.h>
#include <tier4_planning_msgs.h>
#include <tier4_v2x_msgs.h>
#include <visualization_msgs/msg/marker_array.h>
#include <vehicle_info_util/vehicle_info_util.h>

#include <boost/geometry.hpp>
#include <boost/optional.hpp>

#include <lanelet2_core/LaneletMap.h>

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

using namespace acfw::rte;

namespace wch_design
{
namespace planning
{
using TrajectoryPoints = std::vector<TrajectoryPoint>;

namespace bg = boost::geometry;
using Pointbg = bg::model::d2::point_xy<double>;
using Polygon = bg::model::polygon<Pointbg, false>;
// using Line = bg::model::linestring<Point2d>;

using vehicle_info_util::VehicleInfo;

using AC_ROS::geometry_msgs::msg::Pose;

using AC_ROS::tier4_planning_msgs::msg::VelocityLimit;
using AC_ROS::tier4_planning_msgs::msg::VelocityLimitClearCommand;
using AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommand;
using AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommandArray;

// using common_structs::TargetObstacle;

// std::string pre_object_id;
// double pre_objects_detected_time = 0.0;
// double now_objects_detected_time = 0.0;
// int current_object_iter = 0;
// double pre_object_velocity;
// double pre_object_map_velocity;
// double pre_object_acc;
// double pre_object_a;
// double object_a;
// double distance_2;

bool is_showing_debug_info_{true};
bool need_to_clear_vel_limit_{false};
class Obstacle_velocity_limiter : public Obstacle_velocity_limiterBase
{
public:
    using Obstacle_velocity_limiterBase::Obstacle_velocity_limiterBase;
    static constexpr const char* CS_LOADER_SPACE
        = "planning__obstacle_velocity_limiter";

    Obstacle_velocity_limiter(acfw::rte::exec::Runnable::RunnableId runnableId,
        std::string runnableConfig);

    ~Obstacle_velocity_limiter() noexcept = default;

    bool init() noexcept override;

private:
    // Do not change the macro! It's the soa callbacks declare.
    SOA_CALLBACK_DECLARE_FOR_OBSTACLE_VELOCITY_LIMITER()

    transform_frame_ac::tf2_acos::TransformListener* transform_listener_{
        nullptr};

    // cached inputs
    std::shared_ptr<PredictedObjects> dynamic_obstacles_ptr_;
    std::shared_ptr<OccupancyGrid> occupancy_grid_ptr_;
    std::shared_ptr<PointCloud> pointcloud_ptr_;
    lanelet::LaneletMapPtr lanelet_map_ptr_{new lanelet::LaneletMap};
    multilinestring_t static_map_obstacles_;
    std::optional<Float> current_ego_velocity_;
    std::shared_ptr<const AC_ROS::geometry_msgs::msg::PoseStamped>
        current_pose_ptr_;

    int isCommandArray(const ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray* msg);
    double checkObstacleCollision(
        const std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint> & trajectory,
        const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects & dynamic_obstacles,
        VehicleInfo & vehicle_info);
    Pointbg convertPointRosToBoost(const AC_ROS::geometry_msgs::msg::Point & point);
    Polygon getPolygon(
        const AC_ROS::geometry_msgs::msg::Pose & pose, const AC_ROS::geometry_msgs::msg::Vector3 & size,
        const double center_offset, const double l_margin = 0.0, const double w_margin = 0.0);
    // std::string toHexString(const std::uint64_t id);
    // TrajectoryPoint getExtendedTrajectoryPoint(
    //   const double extend_distance, const TrajectoryPoint & goal_point);
    // Trajectory extendTrajectory(
    //   const Trajectory & input, const double extend_distance, const double step_length);
    double calcObjectMaxLength(const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape);
    double calcObjectMinLength(const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape);

    void onParameterCallback (const acfw::cs::client::CSValues& changedValues);

    /// @brief validate the inputs of the node
    /// @param[in] ego_idx trajectory index closest to the current ego pose
    /// @return true if the inputs are valid
    bool validInputs(const boost::optional<size_t>& ego_idx);

    VehicleInfo vehicle_info;    
    Params params_ = Params();

    PreprocessingParameters preprocessing_params_;
    ProjectionParameters projection_params_;
    ObstacleParameters obstacle_params_;
    VelocityParameters velocity_params_;
    Float vehicle_lateral_offset_;
    Float vehicle_front_offset_;
    double check_width;
    double pre_ego_velocity_rate = 1;
    double ego_velocity_rate;

    bool state;
    double lateral_distance;
    double obstacle_max_length;
    double obstacle_min_length;
};

}  // namespace planning
}  // namespace wch_design