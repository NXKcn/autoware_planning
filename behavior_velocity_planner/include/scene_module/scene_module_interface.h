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

#ifndef SCENE_MODULE__SCENE_MODULE_INTERFACE_HPP_
#define SCENE_MODULE__SCENE_MODULE_INTERFACE_HPP_
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/exec/Module.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "acfw/rte/comm/Cm.h"

#include "behavior_velocity_planner/planner_data.h"

#include <builtin_interfaces/msg/time.h>
#include <RTCInterface.h>
#include <SceneInterfaceModule.h>
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include <utilization/util.h>
#include <utilization/arc_lane_util.h>

#include <autoware_auto_planning_msgs.h>
#include <tier4_debug_msgs.h>
#include <tier4_planning_msgs.h>
#include <tier4_v2x_msgs.h>
#include <unique_identifier_msgs.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <visualization_msgs.h>

namespace behavior_velocity_planner
{

using AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId;
using AC_ROS::builtin_interfaces::msg::Time;
using planning::rtc_interface::RTCInterface;

using tier4_autoware_utils::StopWatch;
using AC_ROS::tier4_debug_msgs::msg::Float64Stamped;
using AC_ROS::tier4_planning_msgs::msg::StopFactor;
using AC_ROS::tier4_planning_msgs::msg::StopReason;
using AC_ROS::unique_identifier_msgs::msg::UUID;
using AC_ROS::tier4_planning_msgs::msg::VelocityLimit;

// Only use planning namespace for RTC interface related code
namespace {
using namespace planning;
using namespace wch_design::planning;
using namespace transform_frame_ac;
}

class blind_spot : public rtc_interface::RTCInterface {
public:
  using rtc_interface::RTCInterface::RTCInterface;
 
  
};
 
class crosswalk : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class detection_area : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class intersection : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class no_stopping_area : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class occlusion_spot : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class stop_line : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class traffic_light : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class virtual_traffic_light : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class speed_bump : public rtc_interface::RTCInterface {
  public:
    using rtc_interface::RTCInterface::RTCInterface;
  
    
  };

class crosswalk_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class walk_way_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class traffic_light_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class intersection_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class merge_from_private_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class blind_spot_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;
 
  
};

class detection_area_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class virtual_traffic_light_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class no_stopping_area_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class stop_line_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class occlusion_spot_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class run_out_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class speed_bump_interface : public SceneInterfaceModule {
public:
  using SceneInterfaceModule::SceneInterfaceModule;

  
};

class SceneModuleInterface
{
public:
  explicit SceneModuleInterface(
    const int64_t module_id)
  : module_id_(module_id),
    safe_(false),
    distance_(std::numeric_limits<double>::lowest())
    // logger_(logger),
    // clock_(clock)
  {
  }
  virtual ~SceneModuleInterface() = default;

  virtual bool modifyPathVelocity(PathWithLaneId * path, StopReason * stop_reason) = 0;

  virtual AC_ROS::visualization_msgs::msg::MarkerArray createDebugMarkerArray() = 0;
  virtual AC_ROS::visualization_msgs::msg::MarkerArray createVirtualWallMarkerArray() = 0;

  int64_t getModuleId() const { return module_id_; }
  void setPlannerData(const std::shared_ptr<const PlannerData> & planner_data)
  {
    planner_data_ = planner_data;
  }

  boost::optional<AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommand> getInfrastructureCommand()
  {
    return infrastructure_command_;
  }

  void setInfrastructureCommand(
    const boost::optional<AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommand> & command)
  {
    infrastructure_command_ = command;
  }

  boost::optional<int> getFirstStopPathPointIndex() { return first_stop_path_point_index_; }

  void setActivation(const bool activated) { activated_ = activated; }
  bool isActivated() const { return activated_; }
  bool isSafe() const { return safe_; }
  double getDistance() const { return distance_; }

protected:
  const int64_t module_id_;
  bool activated_;
  bool safe_;
  double distance_;
  std::shared_ptr<const PlannerData> planner_data_;
  boost::optional<AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommand> infrastructure_command_;
  boost::optional<int> first_stop_path_point_index_;

  void setSafe(const bool safe) { safe_ = safe; }
  void setDistance(const double distance) { distance_ = distance; }

  template <class T>
  size_t findEgoSegmentIndex(const std::vector<T> & points) const
  {
    const auto & p = planner_data_;
    return motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      points, p->current_pose.pose, p->ego_nearest_dist_threshold, p->ego_nearest_yaw_threshold);
  }

  template <class T>
  size_t findEgoIndex(const std::vector<T> & points) const
  {
    const auto & p = planner_data_;
    return motion_utils::findFirstNearestIndexWithSoftConstraints(
      points, p->current_pose.pose, p->ego_nearest_dist_threshold, p->ego_nearest_yaw_threshold);
  }
};

class SceneModuleManagerInterface
{
public:
  SceneModuleManagerInterface(exec::Runnable& r, [[maybe_unused]] const char * module_name, int domain_id = 0)
  {
    // const auto ns = std::string("~/debug/") + module_name;
    // pub_debug_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(ns, 1);
    // if (!node.has_parameter("is_publish_debug_path")) {
      // is_publish_debug_path_ = node.declare_parameter("is_publish_debug_path", false);
    // } else {
    //   is_publish_debug_path_ = node.get_parameter("is_publish_debug_path").as_bool();
    // }
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "is_publish_debug_path"});
    is_publish_debug_path_ = csValue;
    // if (is_publish_debug_path_) {
      // pub_debug_path_ = node.create_publisher<autoware_auto_planning_msgs::msg::PathWithLaneId>(
      //   std::string("~/debug/path_with_lane_id/") + module_name, 1);
    // }
    // pub_virtual_wall_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(
    //   std::string("~/virtual_wall/") + module_name, 5);
    // pub_stop_reason_ =
    //   node.create_publisher<tier4_planning_msgs::msg::StopReasonArray>("~/output/stop_reasons", 1);
    // pub_infrastructure_commands_ =
    //   node.create_publisher<tier4_v2x_msgs::msg::InfrastructureCommandArray>(
    //     "~/output/infrastructure_commands", 1);

    // processing_time_publisher_ = std::make_shared<DebugPublisher>(&node, "~/debug");

    if (std::string(module_name) == "crosswalk") {
      Scene_Module_interface_ = r.startModule<crosswalk_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "walkway") {
      Scene_Module_interface_ = r.startModule<walk_way_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "traffic_light") {
      Scene_Module_interface_ = r.startModule<traffic_light_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "intersection") {
      Scene_Module_interface_ = r.startModule<intersection_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "merge_from_private") {
      Scene_Module_interface_ = r.startModule<merge_from_private_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "blind_spot") {
      Scene_Module_interface_ = r.startModule<blind_spot_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "detection_area") {
      Scene_Module_interface_ = r.startModule<detection_area_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "virtual_traffic_light") {
      Scene_Module_interface_ = r.startModule<virtual_traffic_light_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "no_stopping_area") {
      Scene_Module_interface_ = r.startModule<no_stopping_area_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "stop_line") {
      Scene_Module_interface_ = r.startModule<stop_line_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "occlusion_spot") {
      Scene_Module_interface_ = r.startModule<occlusion_spot_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "run_out") {
      Scene_Module_interface_ = r.startModule<run_out_interface>(module_name, domain_id);
    } else if (std::string(module_name) == "speed_bump") {
      Scene_Module_interface_ = r.startModule<speed_bump_interface>(module_name, domain_id);
    }
  }

  virtual ~SceneModuleManagerInterface() = default;

  virtual const char * getModuleName() = 0;

  boost::optional<int> getFirstStopPathPointIndex() { return first_stop_path_point_index_; }

  void updateSceneModuleInstances(
    const std::shared_ptr<const PlannerData> & planner_data,
    const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
  {
    planner_data_ = planner_data;

    launchNewModules(path);
    auto module = getModuleName();
    if(module == std::string("no_stopping_area")) {
      if (iscomfortstopgetModuleExpiredFunction(path)) {
        //如果收到三级故障取消
        if(planner_data_->comfortable_stop_enabled == false) {
          pre_comfortable_stop_enabled = false;
          ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand event;
          event.stamp = migration_utils::getTimeStampNow();
          event.command = true;
          event.sender = "comfort_stop_2";
          InfoLogThrottle(1000, "pub clear velocity limit command");
          publishVelLimitClear(event);
        }
        //如果收到三级故障
        if(planner_data_->comfortable_stop_enabled == true ||
            pre_comfortable_stop_enabled == true) {
          ACRT::tier4_planning_msgs::msg::VelocityLimit event;
          event.stamp = migration_utils::getTimeStampNow();
          event.max_velocity = 0.0;
          event.use_constraints = true;
          event.constraints.min_acceleration = -1.0;
          event.constraints.max_jerk = 0.3;
          event.constraints.min_jerk = -0.3;
          event.sender = "comfort_stop";
          comfortable_stop_active_ = true;
          InfoLogThrottle(1000, "pub velocity limit");
          publishVelLimit(event);
        }
      }
    }
    deleteExpiredModules(path);
  }

  virtual void plan(AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId * path)
  {
    modifyPathVelocity(path);
  }
  bool comfortable_stop_active_;
  bool is_comfortable_stop_active() const { return comfortable_stop_active_; }
  bool pre_comfortable_stop_enabled{false};

protected:
  virtual void modifyPathVelocity(AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId * path)
  {
    StopWatch<std::chrono::milliseconds> stop_watch;
    stop_watch.tic("Total");
    AC_ROS::visualization_msgs::msg::MarkerArray debug_marker_array;
    AC_ROS::visualization_msgs::msg::MarkerArray virtual_wall_marker_array;
    AC_ROS::tier4_planning_msgs::msg::StopReasonArray stop_reason_array;
    stop_reason_array.header.frame_id = "map";
    // stop_reason_array.header.stamp = clock_->now();
    stop_reason_array.header.stamp = migration_utils::getTimeStampNow();

    AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommandArray infrastructure_command_array;
    infrastructure_command_array.stamp = migration_utils::getTimeStampNow();

    first_stop_path_point_index_ = static_cast<int>(path->points.size()) - 1;
    for (const auto & scene_module : scene_modules_) {
      AC_ROS::tier4_planning_msgs::msg::StopReason stop_reason;
      scene_module->setPlannerData(planner_data_);
      auto module = getModuleName();
      if(module == std::string("no_stopping_area")) {
        if(planner_data_->comfortable_stop_enabled == true ||
            pre_comfortable_stop_enabled == true) {
          scene_module->modifyPathVelocity(path, &stop_reason);
        }
        else{
          InfoLogThrottle(1000, "comfort stop disabled || pre_comfortable_stop not enabled");
        }
      }
      else{
        scene_module->modifyPathVelocity(path, &stop_reason);
      }

      if (stop_reason.reason != "") {
        if(stop_reason.reason == "COMFORT_STOP_VELOCITY_LIMITE") {
          ACRT::tier4_planning_msgs::msg::VelocityLimit event;
          event.stamp = migration_utils::getTimeStampNow();
          event.max_velocity = 0.0;
          event.use_constraints = true;
          event.constraints.min_acceleration = -1.0;
          event.constraints.max_jerk = 0.3;
          event.constraints.min_jerk = -0.3;
          event.sender = "comfort_stop";
          comfortable_stop_active_ = true;
          InfoLogThrottle(1000, "pub velocity limit");
          publishVelLimit(event);
        }
        stop_reason_array.stop_reasons.emplace_back(stop_reason);
      }

      if (const auto command = scene_module->getInfrastructureCommand()) {
        infrastructure_command_array.commands.push_back(*command);
      }

      if (scene_module->getFirstStopPathPointIndex() < first_stop_path_point_index_) {
        first_stop_path_point_index_ = scene_module->getFirstStopPathPointIndex();
      }

      for (const auto & marker : scene_module->createDebugMarkerArray().markers) {
        debug_marker_array.markers.push_back(marker);
      }

      for (const auto & marker : scene_module->createVirtualWallMarkerArray().markers) {
        virtual_wall_marker_array.markers.push_back(marker);
      }
    }

    if (!stop_reason_array.stop_reasons.empty()) {
    //   pub_stop_reason_->publish(stop_reason_array);
      publishStopReason(stop_reason_array);
    }
    // pub_infrastructure_commands_->publish(infrastructure_command_array);
    // pub_debug_->publish(debug_marker_array);
    publishInfrastructureCommand(infrastructure_command_array);
    publishDebugMarkerArray(debug_marker_array);
    if (is_publish_debug_path_) {
      AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId debug_path;
      debug_path.header = path->header;
      debug_path.points = path->points;
      // pub_debug_path_->publish(debug_path);
      publishDebugPath(debug_path);
    }
    // pub_virtual_wall_->publish(virtual_wall_marker_array);
    publishVirtualWallMarkerArray(virtual_wall_marker_array);
    // processing_time_publisher_->publish<Float64Stamped>(
    //   std::string(getModuleName()) + "/processing_time_ms", stop_watch.toc("Total"));
    AC_ROS::tier4_debug_msgs::msg::Float64Stamped processing_time;
    processing_time.stamp = migration_utils::getTimeStampNow();
    processing_time.data = stop_watch.toc("Total");
    publishProcessingTime(processing_time);
  }

  virtual void launchNewModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) = 0;

  virtual std::function<bool(const std::shared_ptr<SceneModuleInterface> &)>
  getModuleExpiredFunction(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) = 0;

  virtual bool iscomfortstopgetModuleExpiredFunction(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) = 0;

  virtual void deleteExpiredModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path)
  {
    const auto isModuleExpired = getModuleExpiredFunction(path);

    // Copy container to avoid iterator corruption
    // due to scene_modules_.erase() in unregisterModule()
    const auto copied_scene_modules = scene_modules_;

    for (const auto & scene_module : copied_scene_modules) {
      if (isModuleExpired(scene_module)) {
        unregisterModule(scene_module);
      }
    }
  }

  void publishStopReason(const AC_ROS::tier4_planning_msgs::msg::StopReasonArray & stop_reason_array)
  {
    Scene_Module_interface_->publishStopReason(stop_reason_array);
  }

  void publishInfrastructureCommand(const AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommandArray & infrastructure_command_array)
  {
    Scene_Module_interface_->publishInfrastructureCommand(infrastructure_command_array);
  }

  void publishDebugMarkerArray(const AC_ROS::visualization_msgs::msg::MarkerArray & debug_marker_array)
  {
    Scene_Module_interface_->publishDebugMarkerArray(debug_marker_array);
  }

  void publishDebugPath(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & debug_path)
  {
    Scene_Module_interface_->publishDebugPath(debug_path);
  }

  void publishVirtualWallMarkerArray(const AC_ROS::visualization_msgs::msg::MarkerArray & virtual_wall_marker_array)
  {
    Scene_Module_interface_->publishVirtualWallMarkerArray(virtual_wall_marker_array);
  }

  void publishProcessingTime(const AC_ROS::tier4_debug_msgs::msg::Float64Stamped & processing_time)
  {
    Scene_Module_interface_->publishProcessingTime(processing_time);
  }

  void publishVelLimit(ACRT::tier4_planning_msgs::msg::VelocityLimit & velocity_limit)
  {
    Scene_Module_interface_->publishVelLimit(velocity_limit);
  }

  void publishVelLimitClear(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand & velocity_limit_clear)
  {
    Scene_Module_interface_->publishClearVelLimit(velocity_limit_clear);
  }

  bool isModuleRegistered(const int64_t module_id)
  {
    return registered_module_id_set_.count(module_id) != 0;
  }

  void registerModule(const std::shared_ptr<SceneModuleInterface> & scene_module)
  {
    InfoLog("register task: module = %s, id = %lu", getModuleName(), scene_module->getModuleId());
    registered_module_id_set_.emplace(scene_module->getModuleId());
    scene_modules_.insert(scene_module);
  }

  void unregisterModule(const std::shared_ptr<SceneModuleInterface> & scene_module)
  {
    InfoLog("unregister task: module = %s, id = %lu", getModuleName(), scene_module->getModuleId());
    registered_module_id_set_.erase(scene_module->getModuleId());
    scene_modules_.erase(scene_module);
  }

  template <class T>
  size_t findEgoSegmentIndex(const std::vector<T> & points) const
  {
    const auto & p = planner_data_;
    return motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      points, p->current_pose.pose, p->ego_nearest_dist_threshold, p->ego_nearest_yaw_threshold);
  }

  template <class T>
  size_t findEgoIndex(
    const std::vector<T> & points, const AC_ROS::geometry_msgs::msg::Pose & ego_pose) const
  {
    const auto & p = planner_data_;
    return motion_utils::findFirstNearestIndexWithSoftConstraints(
      points, p->current_pose.pose, p->ego_nearest_dist_threshold, p->ego_nearest_yaw_threshold);
  }

  std::set<std::shared_ptr<SceneModuleInterface>> scene_modules_;
  std::set<int64_t> registered_module_id_set_;

  std::shared_ptr<const PlannerData> planner_data_;

  boost::optional<int> first_stop_path_point_index_;
  // Debug
  bool is_publish_debug_path_ = {false};  // note : this is very heavy debug topic option
 
  // std::shared_ptr<DebugPublisher> processing_time_publisher_;
  SceneInterfaceModule* Scene_Module_interface_ = nullptr;
};

class SceneModuleManagerInterfaceWithRTC : public SceneModuleManagerInterface
{
public:
  SceneModuleManagerInterfaceWithRTC(exec::Runnable& r, const char * module_name, int domain_id = 0)
  : SceneModuleManagerInterface(r,module_name, domain_id)
  {
    if (std::string(module_name) == "blind_spot") {
      rtc_interface_ = r.startModule<blind_spot>(module_name, domain_id);
    } else if (std::string(module_name) == "crosswalk") {
      rtc_interface_ = r.startModule<crosswalk>(module_name, domain_id);
    } else if (std::string(module_name) == "detection_area") {
      rtc_interface_ = r.startModule<detection_area>(module_name, domain_id);
    } else if (std::string(module_name) == "intersection") {
      rtc_interface_ = r.startModule<intersection>(module_name, domain_id);
    } else if (std::string(module_name) == "no_stopping_area") {
      rtc_interface_ = r.startModule<no_stopping_area>(module_name, domain_id);
    } else if (std::string(module_name) == "occlusion_spot") {
      rtc_interface_ = r.startModule<occlusion_spot>(module_name, domain_id);
    } else if (std::string(module_name) == "stop_line") {
      rtc_interface_ = r.startModule<stop_line>(module_name, domain_id);
    } else if (std::string(module_name) == "traffic_light") {
      rtc_interface_ = r.startModule<traffic_light>(module_name, domain_id);
    } else if (std::string(module_name) == "virtual_traffic_light") {
      rtc_interface_ = r.startModule<virtual_traffic_light>(module_name, domain_id);
    } else if (std::string(module_name) == "speed_bump") {
      rtc_interface_ = r.startModule<speed_bump>(module_name, domain_id);
    } else {
      rtc_interface_ = r.startModule<planning::rtc_interface::RTCInterface>(module_name, domain_id);
    }
  }

  void plan(AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId * path) override
  {
    setActivation();
    modifyPathVelocity(path);
    sendRTC(path->header.stamp);
  }

protected:
  planning::rtc_interface::RTCInterface* rtc_interface_ = nullptr;
  std::unordered_map<int64_t, UUID> map_uuid_;

  void sendRTC(const Time & stamp)
  {
    for (const auto & scene_module : scene_modules_) {
      const UUID uuid = getUUID(scene_module->getModuleId());
      updateRTCStatus(uuid, scene_module->isSafe(), scene_module->getDistance(), stamp);
    }
    publishRTCStatus(stamp);
  }

  void setActivation()
  {
    for (const auto & scene_module : scene_modules_) {
      const UUID uuid = getUUID(scene_module->getModuleId());
      scene_module->setActivation(rtc_interface_->isActivated(uuid));
    }
  }

  void updateRTCStatus(
    const UUID & uuid, const bool safe, const double distance, const Time & stamp)
  {
    rtc_interface_->updateCooperateStatus(uuid, safe, distance, distance, stamp);
  }

  void removeRTCStatus(const UUID & uuid) { rtc_interface_->removeCooperateStatus(uuid); }

  void publishRTCStatus(const Time & stamp) { rtc_interface_->publishCooperateStatus(stamp); }

  UUID getUUID(const int64_t & module_id) const
  {
    if (map_uuid_.count(module_id) == 0) {
      UUID uuid;
      std::mt19937 gen(std::random_device{}());
      std::independent_bits_engine<std::mt19937, 8, uint8_t> bit_eng(gen);
      std::generate(std::begin(uuid.uuid), std::end(uuid.uuid), bit_eng);
      return uuid;
    }
    return map_uuid_.at(module_id);
  }

  void generateUUID(const int64_t & module_id)
  {
    // Generate random number
    UUID uuid;
    std::mt19937 gen(std::random_device{}());
    std::independent_bits_engine<std::mt19937, 8, uint8_t> bit_eng(gen);
    std::generate(std::begin(uuid.uuid), std::end(uuid.uuid), bit_eng);
    map_uuid_.insert({module_id, uuid});
  }

  void removeUUID(const int64_t & module_id)
  {
    const auto result = map_uuid_.erase(module_id);
    if (result == 0) {
      WarnLogStream("[removeUUID] module_id = " << module_id << " is not registered.");
    }
  }

  void deleteExpiredModules(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path) override
  {
    const auto isModuleExpired = getModuleExpiredFunction(path);

    // Copy container to avoid iterator corruption
    // due to scene_modules_.erase() in unregisterModule()
    const auto copied_scene_modules = scene_modules_;

    for (const auto & scene_module : copied_scene_modules) {
      if (isModuleExpired(scene_module)) {
        removeRTCStatus(getUUID(scene_module->getModuleId()));
        removeUUID(scene_module->getModuleId());
        unregisterModule(scene_module);
      }
    }
  }
};

}  // namespace behavior_velocity_planner

#endif  // SCENE_MODULE__SCENE_MODULE_INTERFACE_HPP_
