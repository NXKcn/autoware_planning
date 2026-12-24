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
#include "freespace_plannerBase.h"

#include <freespace_planning_algorithms/abstract_algorithm.h>
#include <freespace_planning_algorithms/astar_search.h>
#include <freespace_planning_algorithms/rrtstar.h>
#include <vehicle_info_util/vehicle_info_util.h>
#include <autoware_auto_system_msgs.h>

#include <autoware_auto_planning_msgs.h>
#include <autoware_planning_msgs.h>
#include <geometry_msgs.h>
#include <nav_msgs.h>
#include <std_msgs.h>
#include <tier4_planning_msgs.h>

#include <diagnostic_updater/diagnostic_updater.h>
#include "diagnostic_msgs.h"
#include "autoware_auto_vehicle_msgs.h"

#include <route_handler/route_handler.h>

#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "time_utils/time_utils.h"
#include "tier4_external_api_msgs.h"

#include "obstacle_avoidance_planner/eb_path_optimizer.h"
#include "obstacle_avoidance_planner/utils/utils.h"

#include <deque>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

// sqp相关文件
#include "common/trajectory3d.h"
#include "smooth/qp_path_smoother.h"
#include "qp_smoother/qp_path_smoother.h"

#include "kq_msgs.h"
#include "autoware_auto_mapping_msgs.h"
#include "lanelet2_extension/utility/message_conversion.h"
#include "lanelet2_extension/utility/query.h"

using namespace acfw::rte;
using namespace migration_utils;
using namespace transform_frame_ac;
using namespace Planning;
using namespace AC_ROS::autoware_auto_vehicle_msgs::msg;
using namespace acfw::cs::client;

namespace wch_design
{
namespace planning
{
#define FSP_PARAM "planning__freespace_planner"
using AC_ROS::autoware_auto_vehicle_msgs::msg::ControlModeReport;
using AC_ROS::autoware_auto_planning_msgs::msg::Trajectory;
using AC_ROS::autoware_planning_msgs::msg::LaneletRoute;
using freespace_planning_algorithms::AbstractPlanningAlgorithm;
using freespace_planning_algorithms::MakePlaneStatus;
using freespace_planning_algorithms::AstarParam;
using freespace_planning_algorithms::AstarSearch;
using freespace_planning_algorithms::PlannerCommonParam;
using freespace_planning_algorithms::RRTStar;
using freespace_planning_algorithms::RRTStarParam;
using freespace_planning_algorithms::VehicleShape;
using AC_ROS::geometry_msgs::msg::PoseArray;
using AC_ROS::geometry_msgs::msg::Pose;
using AC_ROS::geometry_msgs::msg::PoseStamped;
using AC_ROS::geometry_msgs::msg::TransformStamped;
using AC_ROS::geometry_msgs::msg::Twist;
using AC_ROS::std_msgs::msg::Bool;
using AC_ROS::nav_msgs::msg::OccupancyGrid;
using AC_ROS::nav_msgs::msg::Odometry;
using AC_ROS::tier4_planning_msgs::msg::Scenario;
using diagnostic_updater::DiagnosticStatusWrapper;
using diagnostic_updater::Updater;
using EngageSrv = AC_ROS::tier4_external_api_msgs::srv::Engage_Response;
using AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin;

struct NodeParam
{
  std::string planning_algorithm;
  double waypoints_velocity;  // constant velocity on planned waypoints [km/h]
  double waypoints_backward_velocity;  // backward velocity on planned waypoints [km/h]
  double lift_velocity;  // velocity on lift trajectory [km/h]
  double update_rate;         // replanning and publishing rate [Hz]
  double th_arrived_distance_m;
  double th_stopped_time_sec;
  double th_stopped_velocity_mps;
  double th_course_out_distance_m;  // collision margin [m]
  double vehicle_shape_margin_m;
  bool replan_when_obstacle_found;
  bool replan_when_course_out;
  bool is_showing_debug_info;
};

struct SQPParam{
    bool is_smoother;                                        //是否开启平滑
    double sqp_fem_weight_fem_pos_deviation;                 //平滑代价权重
    double sqp_fem_weight_path_length;                       //长度代价权重
    double sqp_fem_weight_ref_deviation;                     //相对目标点偏移量代价权重
    double sqp_fem_weight_curvature_constraint_slack_var;    //曲率约束松弛变量权重
    int sqp_fem_max_iter;                                    //osqpsetting max iter
    double sqp_fem_time_limit;                               //osqpsetting time limit
    bool sqp_fem_verbose;                                    //osqpsetting verbose
    bool sqp_fem_scaled_termination;                         //osqpsetting scaled termination
    bool sqp_fem_warm_start;                                 //osqpsetting warm start
    double sqp_fem_bounds_around_refs_range;                 //边界约束限制

    double sqp_min_radius;                                   //最小转弯半径约束，即最大曲率约束
    int sqp_pen_max_iter;                                    //qp迭代次数
    int sqp_sub_max_iter;                                    //迭代次数，与work->info->obj_val变量相关
    double sqp_ftol;                                         //与work->info->obj_val变量相关
    double sqp_ctol;                                         //曲率松弛变量的最大值，硬约束
};

class Freespace_planner : public Freespace_plannerBase
{
public:
    using Freespace_plannerBase::Freespace_plannerBase;

    ~Freespace_planner() noexcept = default;

    bool init() noexcept override;
    bool initTimer(const int &period_ms, const int &delay);

private:
    std::unique_ptr<EBPathOptimizer> eb_freespace_path_optimizer_ptr_;
    services::Timer timer_;

    // std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    // std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<AC_ROS::autoware_auto_system_msgs::msg::AutowareState> autoware_state_;
    Updater updater_{*this};
    
    // params
    NodeParam node_param_;
    Planning::SQPParam sqp_param_;
    QPPathSmoother qp_path_smoother_;
    osqpplanning::common::QPPathSmoother new_qp_path_smoother_;
    VehicleShape vehicle_shape_;

    // variables
    std::unique_ptr<AbstractPlanningAlgorithm> algo_;
    PoseStamped current_pose_;
    PoseStamped start_pose_;
    PoseStamped goal_pose_;
    PoseStamped self_pose_;

    Trajectory trajectory_;
    Trajectory partial_trajectory_;
    Trajectory eb_partial_trajectory_;
    Trajectory sqp_trajectory_;
    Trajectory new_sqp_trajectory_;
    std::vector<size_t> reversing_indices_;
    size_t prev_target_index_;
    size_t target_index_;
    bool is_completed_ = false;
    bool on_goal2_flag_ = false;
    uint8_t planningStatus_ = 0;
    uint8_t controlData_ = 0;
    double length_line_segment_;
    // bool planning_state_ = false;

    int replan_count_threshold_ = 0;
    bool course_out_and_replan_max_ = false;
    int replan_count_ = 0;

    MakePlaneStatus plan_status_;

    std::shared_ptr<LaneletRoute> route_;
    std::shared_ptr<OccupancyGrid> occupancy_grid_;
    std::shared_ptr<Scenario> scenario_;
    std::shared_ptr<Odometry> odom_;
    std::shared_ptr<PoseStamped> goal1_ptr_;
    std::shared_ptr<Bool> is_in_lane_;
    std::shared_ptr<route_handler::RouteHandler> route_handler_;

    std::deque<std::shared_ptr<Odometry>> odom_buffer_;
    std::shared_ptr<ControlModeReport> control_mode_;
    std::shared_ptr<ControlModeReport> last_control_mode_;

    // functions used in the constructor
    PlannerCommonParam getPlannerCommonParam(CSClient& cli);

    // functions, callback
    void AstarTimeLimitCheck(DiagnosticStatusWrapper & stat);
    void AstarAlgorithmsCheck(DiagnosticStatusWrapper & stat);
    void AstarGoalMapCheck(DiagnosticStatusWrapper & stat);
    void AstarGoalCollCheck(DiagnosticStatusWrapper & stat);
    void AstarStartMapCheck(DiagnosticStatusWrapper & stat);
    void AstarStartCollCheck(DiagnosticStatusWrapper & stat);
    void RequestManualOverrideAfterReplanFailure(DiagnosticStatusWrapper & stat);

    void planningStatus_callback(const std::shared_ptr<AC_ROS::kq_msgs::msg::GoalReached> msg);
    
    void onRoute(const std::shared_ptr<LaneletRoute> msg);
    void onOccupancyGrid(const std::shared_ptr<OccupancyGrid> msg);
    void onScenario(const std::shared_ptr<Scenario> msg);
    void onOdometry(const std::shared_ptr<Odometry> msg);
    void on_goal2(const std::shared_ptr<PoseStamped> pose);
    void on_goal1(const std::shared_ptr<PoseStamped> pose);
    void onControlMode(const std::shared_ptr<ControlModeReport> msg);

    void onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle);
    void callEngage();

    void reset();
    bool isPlanRequired();
    MakePlaneStatus planTrajectory();
    void change_state();

    void controlData_callback(const std::shared_ptr<AC_ROS::std_msgs::msg::UInt8> msg);
    void replan_count_threshold_callback(const std::shared_ptr<AC_ROS::std_msgs::msg::UInt8> msg);
    void updateTargetIndex(bool &change_target_index);
    void initializePlanningAlgorithm(CSClient& cli);

    TransformStamped getTransform(const std::string & from, const std::string & to);
    
    void calcGoal2Traj();

    bool isCospPointValid();
    MakePlaneStatus executePlanning(const Pose & start_pose, const Pose & goal_pose, Trajectory & trajectory);
    std::shared_ptr<PoseStamped> cusp_point_ptr_;
    std::shared_ptr<PoseStamped> goal_pose2_ptr_;
    lanelet::LaneletMapPtr lanelet_map_ptr_;
    bool use_back_ = true;
    bool isReverse();

    // Do not change the macro! It's the soa callbacks declare. 
    SOA_CALLBACK_DECLARE_FOR_FREESPACE_PLANNER()
};


}
}