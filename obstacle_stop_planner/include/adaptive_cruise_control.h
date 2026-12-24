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

#ifndef OBSTACLE_STOP_PLANNER__ADAPTIVE_CRUISE_CONTROL_H_
#define OBSTACLE_STOP_PLANNER__ADAPTIVE_CRUISE_CONTROL_H_


#include <autoware_auto_perception_msgs_ros2_event.h>
#include <autoware_auto_planning_msgs_ros2_event.h>
#include <nav_msgs_ros2_event.h>
#include <tier4_debug_msgs_ros2_event.h>
#include <std_msgs_ros2_event.h>

#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <transform_frame_ac/tf2/utils.h>

#include <vector>

#include <acfw/rte/comm/SOAService.h>
#include "acfw/rte/exec/Runnable.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#include "time_utils/time_utils.h"
#include "acfw/rte/services/Logger.h"

using namespace acfw::rte;

namespace motion_planning
{
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using TrajectoryPoints = std::vector<TrajectoryPoint>;

class AdaptiveCruiseController : public exec::Module
{

#define PARAM_NS "planning__obstacle_stop_planner"

public:
  AdaptiveCruiseController(
    exec::Runnable& r, const double vehicle_width, const double vehicle_length,
    const double baselink2front) : 
    Module(r), vehicle_width_(vehicle_width), vehicle_length_(vehicle_length), baselink2front_(baselink2front){}

    // 8 add there
  void insertAdaptiveCruiseVelocityUseObstacleOnly(
    const TrajectoryPoints & trajectory, const int nearest_collision_point_idx,
    const AC_ROS::geometry_msgs::msg::Pose self_pose,
    const std::shared_ptr<ACRT::nav_msgs::msg::Odometry> current_velocity_ptr, bool & need_to_stop,
    TrajectoryPoints * output_trajectory, double nearest_obj_vel, double nearest_obj_yaw, 
    double & col_point_distance, double object_a, double cutin_a, bool doCutIn, bool reset_velocity, 
    double external_velocity_limit_);

  void insertAdaptiveCruiseVelocity(
    const TrajectoryPoints & trajectory, const int nearest_collision_point_idx,
    const AC_ROS::geometry_msgs::msg::Pose self_pose, const pcl::PointXYZ & nearest_collision_point,
    const AC_ROS::builtin_interfaces::msg::Time nearest_collision_point_time,
    const std::shared_ptr<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects> object_ptr,
    const std::shared_ptr<ACRT::nav_msgs::msg::Odometry> current_velocity_ptr, bool * need_to_stop,
    TrajectoryPoints * output_trajectory, const AC_ROS::std_msgs::msg::Header trajectory_header);

  bool startup();
  bool show_debug_info_ = false;
  void declareParams();
  bool initAccaPub(const char* spec)
  {
    auto res = m_aCCa_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_aCCa_pubProvider.enableStateInSchedule();
        m_aCCa_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_aCCa_pubProvider.setPriority(comm::Priority::Medium);
        m_aCCa_pubProvider.setWeight(1);
        m_aCCa_pubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&AdaptiveCruiseController::onAccaPubState, *this));
        m_aCCa_pubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }
  bool initOutaPub(const char* spec)
  {
    auto res = m_outa_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_outa_pubProvider.enableStateInSchedule();
      m_outa_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
      m_outa_pubProvider.setPriority(comm::Priority::Medium);
      m_outa_pubProvider.setWeight(1);
      m_outa_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&AdaptiveCruiseController::onOutaPubState, *this));
      m_outa_pubProvider.start();
    }
    else  
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }
  
  bool initCahaPub(const char* spec)
  {
    auto res = m_cAHa_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_cAHa_pubProvider.enableStateInSchedule();
      m_cAHa_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
      m_cAHa_pubProvider.setPriority(comm::Priority::Medium);
      m_cAHa_pubProvider.setWeight(1);
      m_cAHa_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&AdaptiveCruiseController::onCahaPubState, *this));
      m_cAHa_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }
  
  bool initIidmaPub(const char* spec)
  {
    auto res = m_iIDMa_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_iIDMa_pubProvider.enableStateInSchedule();
      m_iIDMa_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
      m_iIDMa_pubProvider.setPriority(comm::Priority::Medium);
      m_iIDMa_pubProvider.setWeight(1);
      m_iIDMa_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&AdaptiveCruiseController::onIidmaPubState, *this));
      m_iIDMa_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }
  
  bool initCutinaPub(const char* spec)
  {
    auto res = m_cutina_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_cutina_pubProvider.enableStateInSchedule();
      m_cutina_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
      m_cutina_pubProvider.setPriority(comm::Priority::Medium);
      m_cutina_pubProvider.setWeight(1);
      m_cutina_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&AdaptiveCruiseController::onCutinaPubState, *this));
      m_cutina_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }
  
  bool initDocutinPub(const char* spec)
  {
    auto res = m_doCutin_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_doCutin_pubProvider.enableStateInSchedule();
      m_doCutin_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
      m_doCutin_pubProvider.setPriority(comm::Priority::Medium);
      m_doCutin_pubProvider.setWeight(1);
      m_doCutin_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&AdaptiveCruiseController::onDocutinPubState, *this));
      m_doCutin_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }
  
  bool initAccDebugValuesPub(const char* spec)
  {
    auto res = m_acc_debug_values_pubProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
      m_acc_debug_values_pubProvider.enableStateInSchedule();
      m_acc_debug_values_pubProvider.enablePolicy(comm::DispatchPolicy::Default);
      m_acc_debug_values_pubProvider.setPriority(comm::Priority::Medium);
      m_acc_debug_values_pubProvider.setWeight(1);
      m_acc_debug_values_pubProvider.registerHandler<acfw::cm::Service::State>(
          utils::FunctionBuilder(&AdaptiveCruiseController::onAccDebugValuesPubState, *this));
      m_acc_debug_values_pubProvider.start();
    }
    else
    {
      ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
  }

  inline 
  void publishAccDebugValues(ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped & msg) {
    m_acc_debug_values_pubProvider.sendEvent(&msg);
  }

  inline 
  void publishIidma(ACRT::std_msgs::msg::Float64 & msg) {
    m_iIDMa_pubProvider.sendEvent(&msg);
  }

  inline 
  void publishCaha(ACRT::std_msgs::msg::Float64 & msg) {
    m_cAHa_pubProvider.sendEvent(&msg);
  }

  inline 
  void publishCutina(ACRT::std_msgs::msg::Float64 & msg) {
    m_cutina_pubProvider.sendEvent(&msg);
  }

  inline 
  void publishDocutin(ACRT::std_msgs::msg::Float64 & msg) {
    m_doCutin_pubProvider.sendEvent(&msg);
  }
  
  inline 
  void publishAcca(ACRT::std_msgs::msg::Float64 & msg) {
    m_aCCa_pubProvider.sendEvent(&msg);
  }
  
  inline 
  void publishOuta(ACRT::std_msgs::msg::Float64 & msg) {
    m_outa_pubProvider.sendEvent(&msg);
  }
  
private:
  void onAccaPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider AccaPub ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
  }

  void onOutaPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider OutaPub ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
  }

  void onCahaPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider CahaPub ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
  }

  void onIidmaPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider IidmaPub ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
  }
  
  void onCutinaPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider CutinaPub ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
  }

  void onDocutinPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider DocutinPub ACRT::std_msgs::msg::Float64 is called with state = %d.", static_cast<int>(state));
  }

  void onAccDebugValuesPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
  {
    InfoLog("State:EventProvider AccDebugValuesPub ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped is called with state = %d.", static_cast<int>(state));
  }

  comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32MultiArrayStampedProvider> m_acc_debug_values_pubProvider;
  comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_iIDMa_pubProvider;
  comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_cAHa_pubProvider;
  comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_cutina_pubProvider;
  comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_aCCa_pubProvider;
  comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_outa_pubProvider;
  comm::SOAService<ACRT::std_msgs::msg::Float64Provider> m_doCutin_pubProvider;


  /*
   * Parameter
   */
  double vehicle_width_;
  double vehicle_length_;
  double baselink2front_;

  AC_ROS::builtin_interfaces::msg::Time prev_collision_point_time_;
  pcl::PointXYZ prev_collision_point_;
  double prev_target_vehicle_time_ = 0.0;
  double prev_target_vehicle_dist_ = 0.0;
  double prev_target_velocity_ = 0.0;
  bool prev_collision_point_valid_ = false;
  bool prev_obstacle_velocity_judge_to_start_acc_ = false;
  std::vector<ACRT::nav_msgs::msg::Odometry> est_vel_que_;
  double prev_upper_velocity_ = 0.0;
  double pre_col_point_distance = 0.0;
  struct Param
  {
    //!< @brief use tracking objects for estimating object velocity or not
    bool use_object_to_est_vel;

    //!< @brief use pcl for estimating object velocity or not
    bool use_pcl_to_est_vel;

    //!< @brief consider forward vehicle velocity to self upper velocity or not
    bool consider_obj_velocity;

    //!< @brief The distance to extend the polygon length the object in pointcloud-object matching
    double object_polygon_length_margin;

    //!< @brief The distance to extend the polygon width the object in pointcloud-object matching
    double object_polygon_width_margin;

    //!< @brief Maximum time difference treated as continuous points in speed estimation using a
    // point cloud
    double valid_est_vel_diff_time;

    //!< @brief Time width of information used for speed estimation in speed estimation using a
    // point cloud
    double valid_vel_que_time;

    //!< @brief Maximum value of valid speed estimation results in speed estimation using a point
    // cloud
    double valid_est_vel_max;

    //!< @brief Minimum value of valid speed estimation results in speed estimation using a point
    // cloud
    double valid_est_vel_min;

    //!< @brief Embed a stop line if the maximum speed calculated by ACC is lower than this speed
    double thresh_vel_to_stop;

    /* parameter for acc */
    //!< @brief start acc when the velocity of the forward obstacle exceeds this value
    double obstacle_velocity_thresh_to_start_acc;

    //!< @brief stop acc when the velocity of the forward obstacle falls below this value
    double obstacle_velocity_thresh_to_stop_acc;

    //!< @brief supposed minimum acceleration in emergency stop
    double emergency_stop_acceleration;

    //!< @brief supposed minimum acceleration of forward vehicle in emergency stop
    double obstacle_emergency_stop_acceleration;

    //!< @brief supposed idling time to start emergency stop
    double emergency_stop_idling_time;

    //!< @brief minimum distance of emergency stop
    double min_dist_stop;

    //!< @brief supposed maximum acceleration in active cruise control
    double max_standard_acceleration;

    //!< @brief supposed minimum acceleration(deceleration) in active cruise control
    double min_standard_acceleration;

    //!< @brief supposed idling time to react object in active cruise control
    double standard_idling_time;

    //!< @brief minimum distance in active cruise control
    double min_dist_standard;

    //!< @brief supposed minimum acceleration of forward obstacle
    double obstacle_min_standard_acceleration;

    //!< @brief margin to insert upper velocity
    double margin_rate_to_change_vel;

    //!< @brief use time-compensation to calculate distance to forward vehicle
    bool use_time_compensation_to_dist;

    //!< @brief gain of lowpass filter of upper velocity
    double lowpass_gain_;

    //!< @brief when failed to estimate velocity, use rough velocity estimation or not
    bool use_rough_est_vel;

    //!< @brief in rough velocity estimation, front car velocity is
    //!< estimated as self current velocity * this value
    double rough_velocity_rate;

    /* parameter for pid used in acc */
    //!< @brief coefficient P in PID control (used when target dist -current_dist >=0)
    double p_coeff_pos;

    //!< @brief coefficient P in PID control (used when target dist -current_dist <0)
    double p_coeff_neg;

    //!< @brief coefficient D in PID control (used when delta_dist >=0)
    double d_coeff_pos;

    //!< @brief coefficient D in PID control (used when delta_dist <0)
    double d_coeff_neg;

    static constexpr double d_coeff_valid_time = 1.0;
    static constexpr double d_coeff_valid_diff_vel = 20.0;
    static constexpr double d_max_vel_norm = 3.0;
  };
  Param param_;

  double getMedianVel(const std::vector<ACRT::nav_msgs::msg::Odometry> vel_que);
  double lowpass_filter(const double current_value, const double prev_value, const double gain);
  void calcDistanceToNearestPointOnPath(
    const TrajectoryPoints & trajectory, const int nearest_point_idx,
    const AC_ROS::geometry_msgs::msg::Pose & self_pose, const pcl::PointXYZ & nearest_collision_point,
    const AC_ROS::builtin_interfaces::msg::Time & nearest_collision_point_time, double * distance,
    const AC_ROS::std_msgs::msg::Header & trajectory_header);
  double calcTrajYaw(const TrajectoryPoints & trajectory, const int collision_point_idx);
  bool estimatePointVelocityFromObject(
    const std::shared_ptr<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects> object_ptr,
    const double traj_yaw, const pcl::PointXYZ & nearest_collision_point, double * velocity);
  bool estimatePointVelocityFromPcl(
    const double traj_yaw, const pcl::PointXYZ & nearest_collision_point,
    const AC_ROS::builtin_interfaces::msg::Time & nearest_collision_point_time, double * velocity);
  double estimateRoughPointVelocity(double current_vel);
  bool isObstacleVelocityHigh(const double obj_vel);
  double calcUpperVelocity(const double dist_to_col, const double obj_vel, const double self_vel);
  double calcThreshDistToForwardObstacle(const double current_vel, const double obj_vel);
  double calcBaseDistToForwardObstacle(const double current_vel, const double obj_vel);
  double calcTargetVelocity_P(const double target_dist, const double current_dist);
  double calcTargetVelocity_I(const double target_dist, const double current_dist);
  double calcTargetVelocity_D(const double target_dist, const double current_dist);
  double calcTargetVelocityByPID(
    const double current_vel, const double current_dist, const double obj_vel);

  void insertMaxVelocityToPath(
    const AC_ROS::geometry_msgs::msg::Pose self_pose, const double current_vel, const double target_vel,
    const double dist_to_collision_point, TrajectoryPoints * output_trajectory);

  // & add 
  void calcTargetAccByFev(
    const double current_vel, const double dist_to_collision_point, TrajectoryPoints* output_trajectory, const double obj_vel,
    const double obj_a, const double cutin_a, bool doCutIn, std::vector<double> & debugResult, double external_velocity_limit_);
  void insertMaxVelocityToPathByFev(
    const AC_ROS::geometry_msgs::msg::Pose self_pose, const double current_vel, const double target_vel,
    const double dist_to_collision_point, TrajectoryPoints * output_trajectory, const double obj_vel, double obj_a,
    double cutin_a, bool & need_to_stop, bool doCutIn, double external_velocity_limit_);
  
  void registerQueToVelocity(const double vel, const AC_ROS::builtin_interfaces::msg::Time & vel_time);

  /* Debug */
  mutable ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped debug_values_;
  enum DBGVAL {
    ESTIMATED_VEL_PCL = 0,
    ESTIMATED_VEL_OBJ = 1,
    ESTIMATED_VEL_FINAL = 2,
    FORWARD_OBJ_DISTANCE = 3,
    CURRENT_VEL = 4,
    UPPER_VEL_P = 5,
    UPPER_VEL_I = 6,
    UPPER_VEL_D = 7,
    UPPER_VEL_RAW = 8,
    UPPER_VEL = 9
  };
  static constexpr unsigned int num_debug_values_ = 10;
};

}  // namespace motion_planning

#endif  // OBSTACLE_STOP_PLANNER__ADAPTIVE_CRUISE_CONTROL_H_
