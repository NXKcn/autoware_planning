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

#ifndef SCENE_MODULE__RUN_OUT__DYNAMIC_OBSTACLE_HPP_
#define SCENE_MODULE__RUN_OUT__DYNAMIC_OBSTACLE_HPP_

#include "behavior_velocity_planner/planner_data.h"
#include "utilization/path_utilization.h"
#include "utilization/util.h"

#include <tier4_autoware_utils/tier4_autoware_utils.h>

#include <sensor_msgs.h>

#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

// #ifdef ROS_DISTRO_GALACTIC
// #include <tf2_eigen/tf2_eigen.h>
// #else
// #include <tf2_eigen/tf2_eigen.h>
// #endif
#include "transform_frame_ac/tf2_eigen/tf2_eigen.h"

#include <vector>


namespace behavior_velocity_planner
{
using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_perception_msgs::msg::Shape;
using AC_ROS::autoware_auto_planning_msgs::msg::PathPointWithLaneId;
using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using PathPointsWithLaneId = std::vector<AC_ROS::autoware_auto_planning_msgs::msg::PathPointWithLaneId>;

struct DynamicObstacleParam
{
  float min_vel_kmph{0.0};
  float max_vel_kmph{5.0};

  // parameter to convert points to dynamic obstacle
  float diameter{0.1};              // [m]
  float height{2.0};                // [m]
  float max_prediction_time{10.0};  // [sec]
  float time_step{0.5};             // [sec]
  float points_interval{0.1};       // [m]
};

struct PoseWithRange
{
  AC_ROS::geometry_msgs::msg::Pose pose_min;
  AC_ROS::geometry_msgs::msg::Pose pose_max;
};

// since we use the minimum and maximum velocity,
// define the PredictedPath without time_step
struct PredictedPath
{
  std::vector<AC_ROS::geometry_msgs::msg::Pose> path;
  float confidence;
};

// abstracted obstacle information
struct DynamicObstacle
{
  AC_ROS::geometry_msgs::msg::Pose pose;
  std::vector<AC_ROS::geometry_msgs::msg::Point> collision_points;
  AC_ROS::geometry_msgs::msg::Point nearest_collision_point;
  float min_velocity_mps;
  float max_velocity_mps;
  std::vector<ObjectClassification> classifications;
  Shape shape;
  std::vector<PredictedPath> predicted_paths;
};

struct DynamicObstacleData
{
  PredictedObjects predicted_objects;
  pcl::PointCloud<pcl::PointXYZ> obstacle_points;
  AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId path;
  Polygons2d detection_area_polygon;
};

/**
 * @brief base class for creating dynamic obstacles from multiple types of input
 */
class DynamicObstacleCreator
{
public:
  explicit DynamicObstacleCreator() {}
  virtual ~DynamicObstacleCreator() = default;
  virtual std::vector<DynamicObstacle> createDynamicObstacles() = 0;
  void setParam(const DynamicObstacleParam & param) { param_ = param; }
  void setData(
    const PlannerData & planner_data, const PathWithLaneId & path, const Polygons2d & poly)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    // compare map filtered points are subscribed in derived class that needs points
    dynamic_obstacle_data_.predicted_objects = *planner_data.predicted_objects;
    dynamic_obstacle_data_.path = path;
    dynamic_obstacle_data_.detection_area_polygon = poly;
  }

protected:
  DynamicObstacleParam param_;
  DynamicObstacleData dynamic_obstacle_data_;

  // mutex for dynamic_obstacle_data_
  std::mutex mutex_;
};

/**
 * @brief create dynamic obstacles from predicted objects
 */
class DynamicObstacleCreatorForObject : public DynamicObstacleCreator
{
public:
  explicit DynamicObstacleCreatorForObject();
  std::vector<DynamicObstacle> createDynamicObstacles() override;
};

/**
 * @brief create dynamic obstacles from predicted objects, but overwrite the path to be normal to
 *        the path of ego vehicle.
 */
class DynamicObstacleCreatorForObjectWithoutPath : public DynamicObstacleCreator
{
public:
  explicit DynamicObstacleCreatorForObjectWithoutPath();
  std::vector<DynamicObstacle> createDynamicObstacles() override;
};

/**
 * @brief create dynamic obstacles from points.
 *        predicted path is created to be normal to the path of ego vehicle.
 */
class DynamicObstacleCreatorForPoints : public DynamicObstacleCreator
{
public:
  explicit DynamicObstacleCreatorForPoints(exec::Runnable& r);
  std::vector<DynamicObstacle> createDynamicObstacles() override;

private:
  // void onCompareMapFilteredPointCloud(const std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> msg);
};

}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__RUN_OUT__DYNAMIC_OBSTACLE_HPP_
