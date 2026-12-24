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

#ifndef SCENE_MODULE__NO_STOPPING_AREA__SCENE_NO_STOPPING_AREA_HPP_
#define SCENE_MODULE__NO_STOPPING_AREA__SCENE_NO_STOPPING_AREA_HPP_

#define EIGEN_MPL2_ONLY

#include "scene_module/scene_module_interface.h"
#include "utilization/boost_geometry_helper.h"
#include "utilization/state_machine.h"

#include <Eigen/Core>
#include <lanelet2_extension/regulatory_elements/no_stopping_area.h>

#include <autoware_auto_perception_msgs.h>
#include <autoware_auto_planning_msgs.h>
#include <geometry_msgs.h>
#include <boost/optional.hpp>
#include <lanelet2_core/LaneletMap.h>
#include <transform_frame_ac/tf2/LinearMath/Transform.h>

#include <memory>
#include <utility>
#include <vector>

namespace behavior_velocity_planner
{
using PathIndexWithPose = std::pair<size_t, AC_ROS::geometry_msgs::msg::Pose>;  // front index, pose
using PathIndexWithPoint2d = std::pair<size_t, Point2d>;                // front index, point2d
using PathIndexWithOffset = std::pair<size_t, double>;                  // front index, offset

class NoStoppingAreaModule : public SceneModuleInterface
{
public:
  struct DebugData
  {
    double base_link2front;
    std::vector<AC_ROS::geometry_msgs::msg::Pose> stop_poses;
    AC_ROS::geometry_msgs::msg::Pose first_stop_pose;
    std::vector<AC_ROS::geometry_msgs::msg::Point> stuck_points;
    AC_ROS::geometry_msgs::msg::Polygon stuck_vehicle_detect_area;
    AC_ROS::geometry_msgs::msg::Polygon stop_line_detect_area;
  };

  struct PlannerParam
  {
    /**
     * @brief representation of a parameter for no stopping area
     *
     * Ego --|<--stop line margin-->|NoStoppingArea|<--front margin-->|stuck vehicle|---> path
     * Ego --|<--stop line margin-->|NoStoppingArea|<-rear_overhang-->| stop point  |---> path
     *
     */
    double state_clear_time;       //! [s] time to clear stop state
    double stuck_vehicle_vel_thr;  //! [m/s] Threshold of the speed to be recognized as stopped
    double stop_margin;            //! [m] margin to stop line at no stopping area
    double dead_line_margin;       //! [m] dead line to go at no stopping area
    double stop_line_margin;       //! [m] distance from auto-generated stopline to no_stopping_area
    double detection_area_length;  //! [m] used to create detection area polygon
    double stuck_vehicle_front_margin;  //! [m] margin from area end to forward lane
    double path_expand_width;           //! [m] path width to calculate the edge line for both side
  };

public:
  NoStoppingAreaModule(
    const int64_t module_id, const int64_t lane_id,
    const lanelet::autoware::NoStoppingArea & no_stopping_area_reg_elem,
    const PlannerParam & planner_param);

  bool modifyPathVelocity(AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId * path, AC_ROS::tier4_planning_msgs::msg::StopReason * stop_reason) override;

  AC_ROS::visualization_msgs::msg::MarkerArray createDebugMarkerArray() override;
  AC_ROS::visualization_msgs::msg::MarkerArray createVirtualWallMarkerArray() override;

private:
  const int64_t lane_id_;

  mutable bool pass_judged_ = false;
  mutable bool is_stoppable_ = true;
  StateMachine state_machine_;  //! for state

  std::optional<lanelet::autoware::NoStoppingArea> no_stopping_area_reg;

  /**
   * @brief check if the object has a target type for stuck check
   * @param object target object
   * @return true if the object has a target type
   */
  bool isTargetStuckVehicleType(
    const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & object) const;

  /**
   * @brief Check if there is a stopped vehicle in stuck vehicle detect area.
   * @param poly            ego focusing area polygon
   * @param objects_ptr     target objects
   * @return true if exists
   */
  bool checkStuckVehiclesInNoStoppingArea(
    const Polygon2d & poly,
    const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> &
    predicted_obj_arr_ptr);

  /**
   * @brief Check if there is a stop line in "stop line detect area".
   * @param path            ego-car lane
   * @param poly            ego focusing area polygon
   * @return true if exists
   */
  bool checkStopLinesInNoStoppingArea(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path, const Polygon2d & poly);

  /**
   * @brief Calculate the polygon of the path from the ego-car position to the end of the
   * no stopping lanelet (+ extra distance).
   * @param path           ego-car lane
   * @param ego_pose       ego-car pose
   * @param margin         margin from the end point of the ego-no stopping area lane
   * @param extra_dist     extra distance from the end point of the no stopping area lanelet
   * @return generated polygon
   */
  Polygon2d generateEgoComfortNoStoppingAreaLanePolygon(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
    const AC_ROS::geometry_msgs::msg::Pose & ego_pose, const double margin, const double extra_dist) const;
  Polygon2d generateEgoNoStoppingAreaLanePolygon(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
    const AC_ROS::geometry_msgs::msg::Pose & ego_pose, const double margin, const double extra_dist) const;

  /**
   * @brief Calculate the polygon of the path from the ego-car position to the end of the
   * no stopping lanelet (+ extra distance).
   * @param path                  ego-car lane
   * @param stop_line_margin      stop line margin from the stopping area lane
   * @return generated stop line
   */
  boost::optional<LineString2d> getStopLineGeometry2d(
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
    const double stop_line_margin) const;

  /**
   * @brief Calculate if it's possible for ego-vehicle to stop before area consider jerk limit
   * @param self_pose       ego-car pose
   * @param line_pose       stop line pose on the lane
   * @return is stoppable in front of no stopping area
   */
  bool isStoppable(
    const AC_ROS::geometry_msgs::msg::Pose & self_pose, const AC_ROS::geometry_msgs::msg::Pose & line_pose) const;

  /**
   * @brief insert stop point on ego path
   * @param path          original path
   * @param stop_point    stop line point on the lane
   */
  void insertStopPoint(
    AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path, const PathIndexWithPose & stop_point);

  // Key Feature
  const lanelet::autoware::NoStoppingArea & no_stopping_area_reg_elem_;
  std::shared_ptr<const AC_ROS::builtin_interfaces::msg::Time> last_obstacle_found_time_;

  // Parameter
  PlannerParam planner_param_;

  // Debug
  DebugData debug_data_;
};
}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__NO_STOPPING_AREA__SCENE_NO_STOPPING_AREA_HPP_
