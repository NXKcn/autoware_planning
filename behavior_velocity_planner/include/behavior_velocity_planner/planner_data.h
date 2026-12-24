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

#ifndef BEHAVIOR_VELOCITY_PLANNER__PLANNER_DATA_HPP_
#define BEHAVIOR_VELOCITY_PLANNER__PLANNER_DATA_HPP_

#include "route_handler/route_handler.h"

#include <motion_velocity_smoother/smoother/analytical_jerk_constrained_smoother/analytical_jerk_constrained_smoother.h>
#include <motion_velocity_smoother/smoother/smoother_base.h>
#include <vehicle_info_util/vehicle_info_util.h>

#include <autoware_auto_mapping_msgs.h>
#include <autoware_auto_perception_msgs.h>
#include <geometry_msgs.h>
#include <nav_msgs.h>
#include <sensor_msgs.h>
#include <std_msgs.h>
#include <tier4_api_msgs.h>
#include <tier4_planning_msgs.h>
#include <tier4_v2x_msgs.h>

#include <boost/optional.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_routing/RoutingGraphContainer.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <time_utils/time_utils.h>
// CS客户端头文件
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
// #include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <deque>
#include <map>
#include <memory>
#include <vector>

#define PARAM_SPACE "planning__behavior_velocity_planner"
#define PARAM_SPACE_COMMON "planning__common"

namespace behavior_velocity_planner
{
class BehaviorVelocityPlannerNode;
struct PlannerData
{
  explicit PlannerData()
  : vehicle_info_(vehicle_info_util::VehicleInfoUtil().getVehicleInfo())
  {
    // max_stop_acceleration_threshold = node.declare_parameter(
    //   "max_accel", -5.0);  // TODO(someone): read min_acc in velocity_controller.param.yaml?
    // max_stop_jerk_threshold = node.declare_parameter("max_jerk", -5.0);
    // system_delay = node.declare_parameter("system_delay", 0.50);
    // delay_response_time = node.declare_parameter("delay_response_time", 0.50);
    
    // CS客户端启动
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode cs_ret = paramClient.start("conf/user_parameters.json");
    if ((cs_ret != acfw::cs::client::ErrorCode::SUCCESS) && 
      (cs_ret != acfw::cs::client::ErrorCode::ALREADY_INITIALIZED))
    {
        ErrorLog("CS Client init fail : %d", (int)cs_ret);
    }
    
    // 使用CS客户端获取参数
    max_stop_acceleration_threshold = paramClient.get({PARAM_SPACE, "max_accel"});    
    max_stop_jerk_threshold = paramClient.get({PARAM_SPACE, "max_jerk"});
    system_delay = paramClient.get({PARAM_SPACE, "system_delay"});
    delay_response_time = paramClient.get({PARAM_SPACE, "delay_response_time"});
    InfoLog("max_stop_acceleration_threshold: %f", max_stop_acceleration_threshold);
    InfoLog("max_stop_jerk_threshold: %f", max_stop_jerk_threshold);
    InfoLog("system_delay: %f", system_delay);
    InfoLog("delay_response_time: %f", delay_response_time);
  }
  // tf
  AC_ROS::geometry_msgs::msg::PoseStamped current_pose;

  // msgs from callbacks that are used for data-ready
  std::shared_ptr<AC_ROS::geometry_msgs::msg::TwistStamped> current_velocity{std::make_shared<AC_ROS::geometry_msgs::msg::TwistStamped>() };
  std::shared_ptr<AC_ROS::geometry_msgs::msg::AccelWithCovarianceStamped> current_acceleration{std::make_shared<AC_ROS::geometry_msgs::msg::AccelWithCovarianceStamped>()};
  static constexpr double velocity_buffer_time_sec = 10.0;
  std::deque<AC_ROS::geometry_msgs::msg::TwistStamped> velocity_buffer;
  std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> predicted_objects{std::make_shared<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects>()};
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr no_ground_pointcloud;
  // occupancy grid
  std::shared_ptr<AC_ROS::nav_msgs::msg::OccupancyGrid> occupancy_grid;

  // nearest search
  double ego_nearest_dist_threshold;
  double ego_nearest_yaw_threshold;

  bool comfortable_stop_enabled = false;
  bool comfortable_stop_active = false;

  // other internal data
  std::map<int, AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped> traffic_light_id_map;
  // external data
  std::map<int, AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped>
    external_traffic_light_id_map;
  boost::optional<AC_ROS::tier4_api_msgs::msg::CrosswalkStatus> external_crosswalk_status_input;
  boost::optional<AC_ROS::tier4_api_msgs::msg::IntersectionStatus> external_intersection_status_input;
  boost::optional<AC_ROS::tier4_planning_msgs::msg::VelocityLimit> external_velocity_limit;
  std::shared_ptr<AC_ROS::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray> virtual_traffic_light_states{std::make_shared<AC_ROS::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray>()};

  // velocity smoother
  std::shared_ptr<motion_velocity_smoother::SmootherBase> velocity_smoother_;
  // route handler
  std::shared_ptr<route_handler::RouteHandler> route_handler_{std::make_shared<route_handler::RouteHandler>()};
  // parameters
  vehicle_info_util::VehicleInfo vehicle_info_;

  // additional parameters
  double max_stop_acceleration_threshold;
  double max_stop_jerk_threshold;
  double system_delay;
  double delay_response_time;
  double stop_line_extend_length;

  bool isVehicleStopped(const double stop_duration = 0.0) const
  {
    if (velocity_buffer.empty()) {
      return false;
    }

    // Get velocities within stop_duration
    const auto now = migration_utils::getTimeStampNow();
    std::vector<double> vs;
    for (const auto & velocity : velocity_buffer) {
      vs.push_back(velocity.twist.linear.x);

      const auto & s = velocity.header.stamp;
      const auto time_diff =
        migration_utils::getSecFromTimeStamp(now) >= migration_utils::getSecFromTimeStamp(s) ? now.sec - s.sec : 0;  // Note: negative time throws an exception.
      if (time_diff >= stop_duration) {
        break;
      }
    }

    // Check all velocities
    constexpr double stop_velocity = 1e-3;
    for (const auto & v : vs) {
      if (v >= stop_velocity) {
        return false;
      }
    }

    return true;
  }

  std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped> getTrafficSignal(
    const int id) const
  {
    if (traffic_light_id_map.count(id) == 0) {
      return {};
    }
    return std::make_shared<AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped>(
      traffic_light_id_map.at(id));
  }

  std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped>
  getExternalTrafficSignal(const int id) const
  {
    if (external_traffic_light_id_map.count(id) == 0) {
      return {};
    }
    return std::make_shared<AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped>(
      external_traffic_light_id_map.at(id));
  }
};
}  // namespace behavior_velocity_planner

#endif  // BEHAVIOR_VELOCITY_PLANNER__PLANNER_DATA_HPP_
