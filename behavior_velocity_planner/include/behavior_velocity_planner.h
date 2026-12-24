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

#include "behavior_velocity_plannerBase.h"
#include "transform_frame_ac/tf2_acos/transform_listener.h"
#include <mutex>
#include "behavior_velocity_planner/planner_data.h"
#include "behavior_velocity_planner/planner_manager.h"

#include <utilization/path_utilization.h>

// #include <tf2_ros/buffer.h>
// #include <tf2_ros/transform_listener.h>
#include "transform_frame_ac/tf2_eigen/tf2_eigen.h"

// Scene modules
#include <scene_module/blind_spot/manager.h>
#include <scene_module/speed_bump/manager.h>
#include <scene_module/crosswalk/manager.h>
#include <scene_module/detection_area/manager.h>
#include <scene_module/intersection/manager.h>
#include <scene_module/no_stopping_area/manager.h>
#include <scene_module/occlusion_spot/manager.h>
#include <scene_module/run_out/manager.h>
#include <scene_module/stop_line/manager.h>
#include <scene_module/traffic_light/manager.h>
#include <scene_module/virtual_traffic_light/manager.h>
#include "scene_module/run_out/state_machine.h"
#include "scene_module/run_out/utils.h"
#include "scene_module/scene_module_interface.h"

#include <memory>
#include <mutex>
#include <string>
// CS客户端头文件
#include "cs/CSClient.h"
#include "cs/CSTypes.h"


namespace wch_design
{
namespace planning
{
using namespace acfw::rte;
using namespace transform_frame_ac;
using PointCloud2 = AC_ROS::sensor_msgs::msg::PointCloud2;
using behavior_velocity_planner::PlannerData;
using behavior_velocity_planner::BehaviorVelocityPlannerManager;

class Behavior_velocity_planner : public Behavior_velocity_plannerBase
{
public:
    using Behavior_velocity_plannerBase::Behavior_velocity_plannerBase;

    ~Behavior_velocity_planner() noexcept = default;

    bool init() noexcept override;

private:
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_BEHAVIOR_VELOCITY_PLANNER()

private:
    void onParam();
    // publisher
    void publishPathMsg(const AC_ROS::autoware_auto_planning_msgs::msg::Path & msg);
    void publishStopReasonDiagMsg(const AC_ROS::diagnostic_msgs::msg::DiagnosticStatus & msg);

    void publishDebugMarker(const AC_ROS::autoware_auto_planning_msgs::msg::Path & path);

    // function
    bool isDataReady(const PlannerData planner_data) const;
    AC_ROS::autoware_auto_planning_msgs::msg::Path generatePath(
        const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId> input_path_msg,
        const PlannerData & planner_data);

private:
    // Do not change the macro! It's the soa callbacks declare. 

    //  parameter
    double forward_path_length_;
    double backward_path_length_;

    // member
    PlannerData planner_data_;
    BehaviorVelocityPlannerManager planner_manager_;
    bool is_driving_forward_{true};

    // mutex for planner_data_
    std::mutex mutex_;

    tf2_acos::TransformListener* tf2_listener_ = nullptr;

private:
    // 参数变量 - 改为普通类型变量并设置默认值
    double stop_line_extend_length = 5.0;
    bool launch_crosswalk = true;
    bool launch_traffic_light = true;
    bool launch_intersection = true;
    bool launch_blind_spot = true;
    bool launch_detection_area = true;
    bool launch_virtual_traffic_light = true;
    bool launch_no_stopping_area = true;
    bool launch_stop_line = true;
    bool launch_occlusion_spot = true;
    bool launch_run_out = false;
    bool launch_speed_bump = true;
};

}
}