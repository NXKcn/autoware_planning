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

#include "scene_module/no_stopping_area/manager.h"

#include <lanelet2_extension/utility/query.h>

// #include <tf2/utils.h>
#include "transform_frame_ac/tf2/utils.h"

#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace transform_frame_ac;

namespace behavior_velocity_planner
{
using lanelet::autoware::NoStoppingArea;
using motion_utils::calcSignedArcLength;

NoStoppingAreaModuleManager::NoStoppingAreaModuleManager(exec::Runnable& r, int domain_id)
: SceneModuleManagerInterfaceWithRTC(r, getModuleName(), domain_id)
{
  const std::string ns(getModuleName());
  
  auto & pp = planner_param_;
  const auto & vi = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
  
  // 获取参数值
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_state_clear_time"});
  pp.state_clear_time = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_stuck_vehicle_vel_thr"});
  pp.stuck_vehicle_vel_thr = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_stop_margin"});
  pp.stop_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_dead_line_margin"});
  pp.dead_line_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_stop_line_margin"});
  pp.stop_line_margin = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_detection_area_length"});
  pp.detection_area_length = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "no_stopping_area_stuck_vehicle_front_margin"});
  pp.stuck_vehicle_front_margin = csValue;
  
  pp.path_expand_width = vi.vehicle_width_m * 0.5;
}

void NoStoppingAreaModuleManager::launchNewModules(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  InfoLog("NoStoppingAreaModuleManager::launchNewModules");
  uint32_t register_count = 0;
  for (const auto & m : planning_utils::getRegElemMapOnPath<NoStoppingArea>(
         path, planner_data_->route_handler_->getLaneletMapPtr(),
         planner_data_->current_pose.pose)) {
    // Use lanelet_id to unregister module when the route is changed
    const int64_t module_id = m.first->id();
    const int64_t lane_id = m.second.id();
    register_count++;

    if (!isModuleRegistered(module_id)) {
      // assign 1 no stopping area for each module
      registerModule(std::make_shared<NoStoppingAreaModule>(
        module_id, lane_id, *m.first, planner_param_));
      InfoLog("NoStoppingAreaModuleManager register_count: %u", register_count);
      generateUUID(module_id);
      updateRTCStatus(
        getUUID(module_id), true, std::numeric_limits<double>::lowest(), path.header.stamp);
    }
  }
  if(register_count == 0) {
    InfoLog("register_count=0， pub velocity limiter");
  }
}

std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
NoStoppingAreaModuleManager::getModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto no_stopping_area_id_set = planning_utils::getRegElemIdSetOnPath<NoStoppingArea>(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);

  return [no_stopping_area_id_set](const std::shared_ptr<SceneModuleInterface> & scene_module) {
    return no_stopping_area_id_set.count(scene_module->getModuleId()) == 0;
  };
}

bool NoStoppingAreaModuleManager::iscomfortstopgetModuleExpiredFunction(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
{
  const auto no_stopping_area_id_set = planning_utils::getRegElemIdSetOnPath<NoStoppingArea>(
    path, planner_data_->route_handler_->getLaneletMapPtr(), planner_data_->current_pose.pose);
  if(no_stopping_area_id_set.empty()) {
    //InfoLog("no_stopping_area_id_set.empty() = true");
    return true;
  }
  else{
    //InfoLog("no_stopping_area_id_set.not empty() = false");
    const auto & current_pose = planner_data_->current_pose;
    int64_t nearest_lane_id = -1;
    auto min_arc_distance = 100000;
    for (const auto & m : planning_utils::getRegElemMapOnPath<NoStoppingArea>(
         path, planner_data_->route_handler_->getLaneletMapPtr(),
         planner_data_->current_pose.pose)) {
      nearest_lane_id = m.second.id();
      const auto stop_line = getStopLineGeometry2d(path, *m.first, 1);
      const auto stop_point = arc_lane_utils::createTargetPoint(
        path, stop_line.value(), nearest_lane_id, 0, 
        planner_data_->vehicle_info_.max_longitudinal_offset_m);
      const auto & stop_pose = stop_point->second;
      auto arc_distance = motion_utils::calcSignedArcLength(
        path.points, current_pose.pose.position, stop_pose.position);
      const auto arc_distance_abs = std::abs(arc_distance);
      if(arc_distance_abs < min_arc_distance) {
        min_arc_distance = arc_distance_abs;
      }
      
      if(min_arc_distance > 10) {
        std::cout << "min_arc_distance > 10" << std::endl;
        return true;
      }
      else{
        std::cout << "min_arc_distance < 10" << std::endl;
        return false;
      }
    }
    if(nearest_lane_id == -1) {
      return true;
    }
    else{
      return false;
    }
  }
}

boost::optional<LineString2d> NoStoppingAreaModuleManager::getStopLineGeometry2d(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path,
  const lanelet::autoware::NoStoppingArea & no_stopping_area_reg_elem,
  const double stop_line_margin) const
{
  // get stop line from map
  {
    const auto & stop_line = no_stopping_area_reg_elem.stopLine();
    if(stop_line) {
      return planning_utils::extendLine(
        stop_line.value()[0], 
        stop_line.value()[1],
        planner_data_->stop_line_extend_length);
    }
  }
  // auto gen stop line
  {
    LineString2d stop_line;
    /**
     * @brief auto gen no stopping area stop line from area polygon if stop line is not set
     *        ---------------
     * ------col-------------|--> ego path
     *        |     Area     |
     *        ---------------
     */
    for (const auto & no_stopping_area : no_stopping_area_reg_elem.noStoppingAreas()) {
      const auto & area_poly = lanelet::utils::to2D(no_stopping_area).basicPolygon();
      lanelet::BasicLineString2d path_line;
      for (size_t i = 0; i < path.points.size() - 1; ++i) {
        const auto p0 = path.points.at(i).point.pose.position;
        const auto p1 = path.points.at(i + 1).point.pose.position;
        const LineString2d line{{p0.x, p0.y}, {p1.x, p1.y}};
        std::vector<Point2d> collision_points;
        bg::intersection(area_poly, line, collision_points);
        if (collision_points.empty()) {
          continue;
        }
        const double yaw = tier4_autoware_utils::calcAzimuthAngle(p0, p1);
        if (!collision_points.empty()) {
          AC_ROS::geometry_msgs::msg::Point left_point;
          const double w = planner_data_->vehicle_info_.vehicle_width_m;
          const double l = stop_line_margin;
          stop_line.emplace_back(
            -l * std::cos(yaw) + collision_points.front().x() + w * std::cos(yaw + M_PI_2),
            collision_points.front().y() + w * std::sin(yaw + M_PI_2));
          stop_line.emplace_back(
            -l * std::cos(yaw) + collision_points.front().x() + w * std::cos(yaw - M_PI_2),
            collision_points.front().y() + w * std::sin(yaw - M_PI_2));
          return stop_line;
        }
      }
    }
  }
  return {};
}

}  // namespace behavior_velocity_planner
