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

#ifndef SCENE_MODULE__RUN_OUT__SCENE_HPP_
#define SCENE_MODULE__RUN_OUT__SCENE_HPP_

#include "scene_module/run_out/debug.h"
#include "scene_module/run_out/dynamic_obstacle.h"
#include "scene_module/run_out/state_machine.h"
#include "scene_module/run_out/utils.h"
#include "scene_module/scene_module_interface.h"

#include <memory>
#include <string>
#include <vector>

namespace behavior_velocity_planner
{
namespace bg = boost::geometry;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_planning_msgs::msg::PathPointWithLaneId;
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using run_out_utils::PlannerParam;
using AC_ROS::tier4_debug_msgs::msg::Float32Stamped;
using BasicPolygons2d = std::vector<lanelet::BasicPolygon2d>;

class RunOutModule : public SceneModuleInterface
{
public:
  RunOutModule(
    const int64_t module_id, const std::shared_ptr<const PlannerData> & planner_data,
    const PlannerParam & planner_param,
    std::unique_ptr<DynamicObstacleCreator> dynamic_obstacle_creator,
    const std::shared_ptr<RunOutDebug> & debug_ptr);

  bool modifyPathVelocity(AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId * path, AC_ROS::tier4_planning_msgs::msg::StopReason * stop_reason) override;

  AC_ROS::visualization_msgs::msg::MarkerArray createDebugMarkerArray() override;
  AC_ROS::visualization_msgs::msg::MarkerArray createVirtualWallMarkerArray() override;

  void setPlannerParam(const PlannerParam & planner_param);

private:
  // Parameter
  PlannerParam planner_param_;

  // Variable
  BasicPolygons2d partition_lanelets_;
  std::unique_ptr<DynamicObstacleCreator> dynamic_obstacle_creator_;
  std::shared_ptr<RunOutDebug> debug_ptr_;
  std::unique_ptr<run_out_utils::StateMachine> state_machine_;

  // Function
  Polygons2d createDetectionAreaPolygon(const PathWithLaneId & smoothed_path) const;

  boost::optional<DynamicObstacle> detectCollision(
    const std::vector<DynamicObstacle> & dynamic_obstacles,
    const PathWithLaneId & path_points) const;

  float calcCollisionPositionOfVehicleSide(
    const AC_ROS::geometry_msgs::msg::Point & point, const AC_ROS::geometry_msgs::msg::Pose & base_pose) const;

  std::vector<AC_ROS::geometry_msgs::msg::Point> createVehiclePolygon(
    const AC_ROS::geometry_msgs::msg::Pose & base_pose) const;

  std::vector<DynamicObstacle> checkCollisionWithObstacles(
    const std::vector<DynamicObstacle> & dynamic_obstacles,
    std::vector<AC_ROS::geometry_msgs::msg::Point> poly, const float travel_time) const;

  boost::optional<DynamicObstacle> findNearestCollisionObstacle(
    const PathWithLaneId & path, const AC_ROS::geometry_msgs::msg::Pose & base_pose,
    std::vector<DynamicObstacle> & dynamic_obstacles) const;

  boost::optional<AC_ROS::geometry_msgs::msg::Pose> calcPredictedObstaclePose(
    const std::vector<PredictedPath> & predicted_paths, const float travel_time,
    const float velocity_mps) const;

  bool checkCollisionWithShape(
    const Polygon2d & vehicle_polygon, const PoseWithRange pose_with_range, const Shape & shape,
    std::vector<AC_ROS::geometry_msgs::msg::Point> & collision_points) const;

  bool checkCollisionWithCylinder(
    const Polygon2d & vehicle_polygon, const PoseWithRange pose_with_range, const float radius,
    std::vector<AC_ROS::geometry_msgs::msg::Point> & collision_points) const;

  bool checkCollisionWithBoundingBox(
    const Polygon2d & vehicle_polygon, const PoseWithRange pose_with_range,
    const AC_ROS::geometry_msgs::msg::Vector3 & dimension,
    std::vector<AC_ROS::geometry_msgs::msg::Point> & collision_points) const;

  bool checkCollisionWithPolygon() const;

  std::vector<AC_ROS::geometry_msgs::msg::Point> createBoundingBoxForRangedPoints(
    const PoseWithRange & pose_with_range, const float x_offset, const float y_offset) const;

  boost::optional<AC_ROS::geometry_msgs::msg::Pose> calcStopPoint(
    const boost::optional<DynamicObstacle> & dynamic_obstacle, const PathWithLaneId & path,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose, const float current_vel,
    const float current_acc) const;

  void insertStopPoint(
    const boost::optional<AC_ROS::geometry_msgs::msg::Pose> stop_point,
    AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path);

  void insertVelocityForState(
    const boost::optional<DynamicObstacle> & dynamic_obstacle, const PlannerData planner_data,
    const PlannerParam & planner_param, const PathWithLaneId & smoothed_path,
    PathWithLaneId & output_path);

  void insertStoppingVelocity(
    const boost::optional<DynamicObstacle> & dynamic_obstacle,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose, const float current_vel, const float current_acc,
    PathWithLaneId & output_path);

  void insertApproachingVelocity(
    const DynamicObstacle & dynamic_obstacle, const AC_ROS::geometry_msgs::msg::Pose & current_pose,
    const float approaching_vel, const float approach_margin, PathWithLaneId & output_path);

  void applyMaxJerkLimit(
    const AC_ROS::geometry_msgs::msg::Pose & current_pose, const float current_vel, const float current_acc,
    PathWithLaneId & path) const;

  std::vector<DynamicObstacle> excludeObstaclesOutSideOfPartition(
    const std::vector<DynamicObstacle> & dynamic_obstacles, const PathWithLaneId & path,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose) const;

  void publishDebugValue(
    const PathWithLaneId & path, const std::vector<DynamicObstacle> extracted_obstacles,
    const boost::optional<DynamicObstacle> & dynamic_obstacle,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose) const;
};
}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__RUN_OUT__SCENE_HPP_
