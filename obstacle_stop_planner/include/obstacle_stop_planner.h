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

#ifndef OBSTACLE_STOP_PLANNER__NODE_HPP_
#define OBSTACLE_STOP_PLANNER__NODE_HPP_

#pragma once

#include "obstacle_stop_plannerBase.h"

#include "adaptive_cruise_control.h"
#include "debug_marker.h"
#include "planner_data.h"
#include "utils.h"
#include "common_structs.h"
#include "planner_utils.h"
#include "polygon_utils.h"
#include "perception_utils/predicted_path_utils.h"

#include <motion_utils/trajectory/tmp_conversion.h>
#include <motion_utils/trajectory/trajectory.h>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <pcl_ros/transforms.h>

#include <tier4_autoware_utils/math/unit_conversion.h>
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include <vehicle_info_util/vehicle_info_util.h>
#include "time_utils/time_utils.h"

#include <autoware_auto_perception_msgs_ros2_event.h>
#include <autoware_auto_planning_msgs_ros2_event.h>
#include <diagnostic_msgs_ros2_event.h>
#include <geometry_msgs_ros2_event.h>
#include <sensor_msgs_ros2_event.h>
#include <tier4_debug_msgs_ros2_event.h>
#include <tier4_planning_msgs_ros2_event.h>
#include <kq_msgs_ros2_event.h>

#include <boost/assert.hpp>
#include <boost/assign/list_of.hpp>
#include <boost/geometry.hpp>

#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <transform_frame_ac/tf2_acos/transform_listener.h>

#include <map>
#include <memory>
#include <mutex>
#include <vector>
#include <chrono>
#include <iostream>
#include <boost/algorithm/clamp.hpp>

#define EIGEN_MPL2_ONLY

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <transform_frame_ac/tf2/utils.h>

#include <transform_frame_ac/tf2_eigen/tf2_eigen.h>
#include <transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <component_interface_specs/planning.h>
#include <mission_planner/arrival_checker.h>

#include "diagnostic_updater/diagnostic_updater.h"
#include "geometry_msgs_ros2_event.h"

using namespace acfw::rte;
using namespace migration_utils;
using diagnostic_updater::DiagnosticStatusWrapper;
using diagnostic_updater::Updater;

namespace motion_planning
{

namespace bg = boost::geometry;

using ACRT::autoware_auto_perception_msgs::msg::PredictedObjects;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject;
using AC_ROS::autoware_auto_perception_msgs::msg::PredictedPath;
using ACRT::diagnostic_msgs::msg::DiagnosticStatus;
using AC_ROS::diagnostic_msgs::msg::KeyValue;
using ACRT::geometry_msgs::msg::AccelWithCovarianceStamped;
using AC_ROS::geometry_msgs::msg::Point;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::geometry_msgs::msg::TransformStamped;
using ACRT::nav_msgs::msg::Odometry;
using ACRT::sensor_msgs::msg::PointCloud2;
using AC_ROS::std_msgs::msg::Header;
using AC_ROS::builtin_interfaces::msg::Time;

using ACRT::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using tier4_autoware_utils::Point2d;
using tier4_autoware_utils::Polygon2d;
using AC_ROS::tier4_debug_msgs::msg::BoolStamped;
using ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped;
using AC_ROS::tier4_debug_msgs::msg::Float32Stamped;
using ACRT::tier4_planning_msgs::msg::ExpandStopRange;
using ACRT::tier4_planning_msgs::msg::VelocityLimit;
using ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand;
using vehicle_info_util::VehicleInfo;

using TrajectoryPoints = std::vector<TrajectoryPoint>;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

// using object_msgs::msg::AccTargetInformation;
using ACRT::kq_msgs::msg::AebInformation;
using RouteState = planning_interface::RouteState;
using PoseStamped = AC_ROS::geometry_msgs::msg::PoseStamped;
// 后向精准停障
extern bool is_first_idx;

class Obstacle_stop_planner : public wch_design::planning::Obstacle_stop_plannerBase
{
public:
    using Obstacle_stop_plannerBase::Obstacle_stop_plannerBase;

    ~Obstacle_stop_planner() noexcept = default;

    bool init() noexcept override;

private:


    bool is_stopped_{false};
    bool is_first_low_current_vel_{true};

    AdaptiveCruiseController* acc_controller_ = nullptr;
    ObstacleStopPlannerDebugNode* debug_ptr_ = nullptr;
 
    boost::optional<StopPoint> latest_stop_point_{boost::none};
    boost::optional<SlowDownSection> latest_slow_down_section_{boost::none};
    transform_frame_ac::tf2_acos::TransformListener* tf_listener_ = nullptr;

    std::shared_ptr<PointCloud2> obstacle_ros_pointcloud_ptr_{nullptr};
    std::shared_ptr<PredictedObjects> object_ptr_{nullptr};

    Time last_detect_time_collision_point_;
    Time last_detect_time_slowdown_point_;
    
    std::shared_ptr<Odometry> current_velocity_ptr_{nullptr}; // 举斗前行的里程计信息
    std::shared_ptr<AccelWithCovarianceStamped> current_acceleration_ptr_{nullptr};
    bool is_driving_forward_{true};

    bool set_velocity_limit_{false};

    VehicleInfo vehicle_info_;
    NodeParam node_param_;
    StopParam stop_param_;
    SlowDownParam slow_down_param_;
    bool is_showing_debug_info_;
    std::string pre_object_id;
    // 记录上一拍的时间戳
    double pre_objects_detected_time = 0.0;
    double now_objects_detected_time = 0.0;
    int current_object_iter = 0;
    double pre_object_velocity ;
    double pre_object_map_velocity;
    double pre_object_acc;
    double pre_object_a;
    double object_a;

    double external_velocity_limit_;         // current external_velocity_limit 0301
    int mine_drive_limit_priority_ = 0;      // 用于自车优先级判定

    uint8_t planningStatus_ = 0;
    uint8_t controlData_ = 0;
    // bool planning_state_ = false;

    bool dumping_stopped_due_to_encountering_debris_ = false;
    Updater updater_{*this};

    // mutex for vehicle_info_, stop_param_, current_acc_, obstacle_ros_pointcloud_ptr_
    // NOTE: shared_ptr itself is thread safe so we do not have to care if *ptr is not used
    //   (current_velocity_ptr_)
    std::mutex mutex_;

    RouteState::Message state_;

    std::unique_ptr<planning::mission_planner::ArrivalChecker> arrival_checker_;

    // 后向停障
    bool is_driving_backward = false;
    bool is_driving = false;
    uint8_t prev_obstacle_label_ = 0;
    double prev_min_collision_distance_ = 0.0;
    
    std::vector<int64_t> current_lanelet_ids_{0};
    std::mutex lanelet_id_mutex_;

    struct AccTargetInformation
    {
        double sf_dstcipvobjlgt;    // -200 209.55    cipv目标纵向距离
        int sf_stcipvobjdynppty;    // 0 7            cipv目标动态属性 (0: moving; 1: static; 2: stop) 这里只给 0 1
        int sf_stfusnenvtlobj;      // 0 7            传感器融合状态 (0: 无融合; 1: 单雷达; 2: 单摄像头; 3. 融合; 4. 预测) 定值给3
        int sf_stsenrun;            // 0 3            传感器工作状态 (0: 都工作; 1: 单摄像头工作; 2: 单雷达工作; 3: 都不工作) 定值给0
        double sf_vrelcipvobjlgt;   // -60 67.5       cipv目标纵向相对速度
        int sf_nocipvobjidn;        // -1 245         cipv目标id    通过实际id给出对应数字
        double sf_arelcipvobjlgt;   // -10 10.47      cipv目标纵向相对加速度
        int sf_bcipvobj;            // 0 3            cipv目标当前时刻存在状态 bool 给1就行
    };
    AccTargetInformation acc_target_information;

    // struct AebInformation{
        // int label;
        // double perception_info_obj_x; // 目标纵向距离
        // double perception_info_obj_y; // 目标横向距离
        // double perception_info_obj_vx; // 目标纵向速度
        // double perception_info_obj_vy; // 目标横向速度
        // int perception_info_obj_means_flag; // 目标状态确认 0 无目标 1 预测 2 稳定跟踪
        // int perception_info_obj_move_flag; // 目标移动状态 0 静止 1 移动
    // };
    // AebInformation aeb_information;
    
    void change_state();
    
    void searchObstacle(
        const TrajectoryPoints & decimate_trajectory, TrajectoryPoints & output,
        PlannerData & planner_data, const Header & trajectory_header, const VehicleInfo & vehicle_info,
        const StopParam & stop_param, const PointCloud2::SharedPtr obstacle_ros_pointcloud_ptr);

    void HandleSoilDisposalStop(DiagnosticStatusWrapper & stat);

    void searchObstacleWithObject(
        const TrajectoryPoints &decimate_trajectory, TrajectoryPoints &output,
        PlannerData &planner_data, const Header &trajectory_header, const StopParam & stop_param);

    void insertVelocity(
        TrajectoryPoints & trajectory, PlannerData & planner_data, const Header & trajectory_header,
        const VehicleInfo & vehicle_info, const double current_acc, const double current_vel,
        const StopParam & stop_param);

    void raiseLowerOfDumpbed(
        const double lift_position_distance, TrajectoryPoints &trajectory);

    bool searchPointcloudNearTrajectory(
        const TrajectoryPoints & trajectory, const PointCloud2::ConstSharedPtr & input_points_ptr,
        PointCloud::Ptr output_points_ptr, const Header & trajectory_header,
        const VehicleInfo & vehicle_info, const StopParam & stop_param);

    int64_t getCurrentLaneletId();
        
    StopPoint createTargetPoint(
        const int idx, const double margin, const TrajectoryPoints & base_trajectory,
        const double dist_remain, const bool is_rear_search = false);

    StopPoint searchInsertPoint(
        const int idx, const TrajectoryPoints & base_trajectory, const double dist_remain,
        const StopParam &stop_param);

    StopPoint searchBackwardInsertPoint(
        const int idx, const TrajectoryPoints & base_trajectory, const double dist_remain,
        const StopParam &stop_param, const PlannerData & planner_data, const vehicle_info_util::VehicleInfo & vehicle_info, const bool is_rear_search);

    SlowDownSection createSlowDownSection(
        const int idx, const TrajectoryPoints & base_trajectory, const double lateral_deviation,
        const double dist_remain, const double dist_vehicle_to_obstacle,
        const VehicleInfo & vehicle_info, const double current_acc, const double current_vel);

    SlowDownSection createSlowDownSectionFromMargin(
        const int idx, const TrajectoryPoints & base_trajectory, const double forward_margin,
        const double backward_margin, const double velocity);

    void insertSlowDownSection(const SlowDownSection & slow_down_section, TrajectoryPoints & output);

    TrajectoryPoints trimTrajectoryWithIndexFromSelfPose(
        const TrajectoryPoints & input, const Pose & self_pose, size_t & index);

    void setExternalVelocityLimit();

    void resetExternalVelocityLimit(const double current_acc, const double current_vel);

    void publishDebugData(
        const PlannerData & planner_data, const double current_acc, const double current_vel);

    void declareParameters();
    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_OBSTACLE_STOP_PLANNER()
};


}  // namespace motion_planning

#endif  // OBSTACLE_STOP_PLANNER__NODE_HPP_

