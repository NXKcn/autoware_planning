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

#include "adaptive_cruise_control.h"


#include <boost/algorithm/clamp.hpp>
#include <boost/assert.hpp>
#include <boost/assign/list_of.hpp>
#include <boost/format.hpp>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h>


#include <algorithm>
#include <limits>
#include <string>
#include <vector>

namespace bg = boost::geometry;
using Point = bg::model::d2::point_xy<double>;
using Polygon = bg::model::polygon<Point, false>;
using Line = bg::model::linestring<Point>;
using namespace transform_frame_ac;
using namespace migration_utils;

namespace
{
Point convertPointRosToBoost(const AC_ROS::geometry_msgs::msg::Point & point)
{
  const Point point2d(point.x, point.y);
  return point2d;
}

AC_ROS::geometry_msgs::msg::Vector3 rpyFromQuat(const AC_ROS::geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion quat(q.x, q.y, q.z, q.w);
  tf2::Matrix3x3 mat(quat);
  double roll, pitch, yaw;
  mat.getRPY(roll, pitch, yaw);
  AC_ROS::geometry_msgs::msg::Vector3 rpy;
  rpy.x = roll;
  rpy.y = pitch;
  rpy.z = yaw;
  return rpy;
}

Polygon getPolygon(
  const AC_ROS::geometry_msgs::msg::Pose & pose, const AC_ROS::geometry_msgs::msg::Vector3 & size,
  const double center_offset, const double l_margin = 0.0, const double w_margin = 0.0)
{
  Polygon obj_poly;
  AC_ROS::geometry_msgs::msg::Vector3 obj_rpy = rpyFromQuat(pose.orientation);

  double l = size.x * std::cos(obj_rpy.y) + l_margin;
  double w = size.y * std::cos(obj_rpy.x) + w_margin;
  double co = center_offset;
  bg::exterior_ring(obj_poly) = boost::assign::list_of<Point>(l / 2.0 + co, w / 2.0)(
    -l / 2.0 + co, w / 2.0)(-l / 2.0 + co, -w / 2.0)(l / 2.0 + co, -w / 2.0)(l / 2.0 + co, w / 2.0);

  // rotate polygon
  bg::strategy::transform::rotate_transformer<bg::radian, double, 2, 2> rotate(
    -obj_rpy.z);  // original:clockwise rotation
  Polygon rotate_obj_poly;
  bg::transform(obj_poly, rotate_obj_poly, rotate);
  // translate polygon
  bg::strategy::transform::translate_transformer<double, 2, 2> translate(
    pose.position.x, pose.position.y);
  Polygon translate_obj_poly;
  bg::transform(rotate_obj_poly, translate_obj_poly, translate);
  return translate_obj_poly;
}

double getDistanceFromTwoPoint(
  const AC_ROS::geometry_msgs::msg::Point & point1, const AC_ROS::geometry_msgs::msg::Point & point2)
{
  const double dx = point1.x - point2.x;
  const double dy = point1.y - point2.y;
  const double dist = std::hypot(dx, dy);
  return dist;
}

[[maybe_unused]] double normalizeRadian(
  const double rad, const double min_rad = -boost::math::constants::pi<double>(),
  const double max_rad = boost::math::constants::pi<double>())
{
  const auto value = std::fmod(rad, 2 * boost::math::constants::pi<double>());
  if (min_rad < value && value <= max_rad) {
    return value;
  } else {
    return value - std::copysign(2 * boost::math::constants::pi<double>(), value);
  }
}

constexpr double sign(const double value)
{
  if (value > 0) {
    return 1.0;
  } else if (value < 0) {
    return -1.0;
  } else {
    return 0.0;
  }
}
}  // namespace

namespace motion_planning
{
bool AdaptiveCruiseController::startup()
{
  // get parameter
  declareParams();
  return true;
}

void AdaptiveCruiseController::insertAdaptiveCruiseVelocity(
  const TrajectoryPoints & trajectory, const int nearest_collision_point_idx,
  const AC_ROS::geometry_msgs::msg::Pose self_pose, const pcl::PointXYZ & nearest_collision_point,
  const AC_ROS::builtin_interfaces::msg::Time nearest_collision_point_time,
  const std::shared_ptr<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects> object_ptr,
  const std::shared_ptr<ACRT::nav_msgs::msg::Odometry> current_velocity_ptr, bool * need_to_stop,
  TrajectoryPoints * output_trajectory, const AC_ROS::std_msgs::msg::Header trajectory_header)
{
  debug_values_.data.clear();
  debug_values_.data.resize(num_debug_values_, 0.0);

  const double current_velocity = current_velocity_ptr->twist.twist.linear.x;
  double col_point_distance;
  double point_velocity;
  bool success_estimate_vel = false;
  /*
   * calc distance to collision point
   */
  calcDistanceToNearestPointOnPath(
    trajectory, nearest_collision_point_idx, self_pose, nearest_collision_point,
    nearest_collision_point_time, &col_point_distance, trajectory_header);

  /*
   * calc yaw of trajectory at collision point
   */
  const double traj_yaw = calcTrajYaw(trajectory, nearest_collision_point_idx);

  /*
   * estimate velocity of collision point
   */
  if (param_.use_pcl_to_est_vel) {
    if (estimatePointVelocityFromPcl(
          traj_yaw, nearest_collision_point, nearest_collision_point_time, &point_velocity)) {
      success_estimate_vel = true;
    }
  }

  if (param_.use_object_to_est_vel) {
    if (estimatePointVelocityFromObject(
          object_ptr, traj_yaw, nearest_collision_point, &point_velocity)) {
      success_estimate_vel = true;
    }
  }

  if (param_.use_rough_est_vel && !success_estimate_vel) {
    point_velocity = estimateRoughPointVelocity(current_velocity);
    success_estimate_vel = true;
  }

  if (!success_estimate_vel) {
    // if failed to estimate velocity, need to stop
    DebugLogThrottle(1000, "Failed to estimate velocity of forward vehicle. Insert stop line.");
    *need_to_stop = true;
    prev_upper_velocity_ = current_velocity;  // reset prev_upper_velocity
    prev_target_velocity_ = 0.0;

    m_acc_debug_values_pubProvider.sendEvent(&debug_values_);
    return;
  }

  // calculate max(target) velocity of self
  const double upper_velocity =
    calcUpperVelocity(col_point_distance, point_velocity, current_velocity);
  m_acc_debug_values_pubProvider.sendEvent(&debug_values_);

  if (upper_velocity <= param_.thresh_vel_to_stop) {
    // if upper velocity is too low, need to stop
    DebugLogThrottle(1000, "Upper velocity is too low. Insert stop line.");
    *need_to_stop = true;
    return;
  }

  /*
   * insert max velocity
   */
  insertMaxVelocityToPath(
    self_pose, current_velocity, upper_velocity, col_point_distance, output_trajectory);
  *need_to_stop = false;
}

/**
 * @brief 增加 insertAdaptiveCruiseVelocityUseObstacleOnly 函数， 直接使用Object信息做Acc。
 *
 * @param trajectory
 * @param nearest_collision_point_idx
 * @param self_pose
 * @param current_velocity_ptr
 * @param need_to_stop
 * @param output_trajectory
 * @param nearest_obj_vel
 * @param nearest_obj_yaw
 * @param col_point_distance
 * @param object_a 障碍物加速度
 */
void AdaptiveCruiseController::insertAdaptiveCruiseVelocityUseObstacleOnly(
    const TrajectoryPoints & trajectory, const int nearest_collision_point_idx,
    const AC_ROS::geometry_msgs::msg::Pose self_pose,
    const std::shared_ptr<ACRT::nav_msgs::msg::Odometry> current_velocity_ptr, bool & need_to_stop,
    TrajectoryPoints * output_trajectory, double nearest_obj_vel, double nearest_obj_yaw, 
    double & col_point_distance, double object_a, double cutin_a, bool doCutIn, bool reset_velocity, 
    double external_velocity_limit_)
{
    debug_values_.data.clear();
    debug_values_.data.resize(num_debug_values_, 0.0);

    const double current_velocity = current_velocity_ptr->twist.twist.linear.x;
    // double col_point_distance;
    double point_velocity;
    // bool success_estimate_vel = false;

    // * 直接使用轨迹上的点进行计算 1217 close
    // calcDistanceToNearestPositionOnPathUseObstacleOnly(
    //    trajectory, nearest_collision_point_idx, self_pose, &col_point_distance);
    // * 1107 add 在仿真测试时，发现相对距离一直在跳变，这里增加对于相对距离的平滑，这里使用的是两次的实际距离
    // * 障碍物 id相同，则平滑速度

    if(!reset_velocity){
        col_point_distance = 0.8 * col_point_distance + 0.2 * pre_col_point_distance;
    }
    pre_col_point_distance = col_point_distance;

    // * calc yaw of trajectory at collision point 估计障碍物点的速度
    // std::cout<< " into calcTrajYaw "<<std::endl;
    const double traj_yaw = calcTrajYaw(trajectory, nearest_collision_point_idx);

    // * 直接使用记录的obj速度朝向信息，判定对应的朝向
    point_velocity = nearest_obj_vel * std::cos(nearest_obj_yaw - traj_yaw);
    // debug_values_.data.at(DBGVAL::ESTIMATED_VEL_OBJ) = point_velocity; // TODO fixme

    // * 根据障碍物距离、当前速度、参数，判断是否能够进入acc跟车，或紧急制动，得到对应速度 upper_velocity
    // std::cout <<" into calcUpperVelocity "<<std::endl;
    const double upper_velocity =
        calcUpperVelocity(col_point_distance, point_velocity, current_velocity);
    // if (upper_velocity <= param_.thresh_vel_to_stop) { debug_values_.data.at(DBGVAL::ESTIMATED_VEL_PCL) = 999;}
    // m_acc_debug_values_pubProvider.sendEvent(&debug_values_);
    // * thresh_vel_to_stop 0.5

    // if (upper_velocity <= param_.thresh_vel_to_stop) {
    //   // if upper velocity is too low, need to stop
    //   std::cout<<"目标速度太小，需要停车！！！！！！"<<std::endl;
    //   DebugLogThrottle(1000, "Upper velocity is too low. Insert stop line.");
    //   need_to_stop = true;
    //   return;
    // }
    /* insert max velocity
    */
    // insertMaxVelocityToPath(
    //   self_pose, current_velocity, upper_velocity, col_point_distance, output_trajectory);
    // need_to_stop = false;
    // std::cout<<" into insertMaxVelocityToPathByFev <<std::endl;
    insertMaxVelocityToPathByFev(
        self_pose, current_velocity,upper_velocity, col_point_distance, output_trajectory,point_velocity, object_a, cutin_a, need_to_stop,doCutIn,external_velocity_limit_);

}

void AdaptiveCruiseController::calcDistanceToNearestPointOnPath(
  const TrajectoryPoints & trajectory, const int nearest_point_idx,
  const AC_ROS::geometry_msgs::msg::Pose & self_pose, const pcl::PointXYZ & nearest_collision_point,
  const AC_ROS::builtin_interfaces::msg::Time & nearest_collision_point_time, double * distance,
  const AC_ROS::std_msgs::msg::Header & trajectory_header)
{
  if (trajectory.size() == 0) {
    DebugLogThrottle(1000, "input path is too short(size=0)");
    *distance = 0;
    return;
  }

  // get self polygon
  AC_ROS::geometry_msgs::msg::Vector3 self_size;
  self_size.x = vehicle_length_;
  self_size.y = vehicle_width_;
  double self_offset = baselink2front_ - vehicle_length_ / 2.0;
  Polygon self_poly = getPolygon(self_pose, self_size, self_offset);

  // get nearest point
  Point nearest_point2d(nearest_collision_point.x, nearest_collision_point.y);

  if (nearest_point_idx <= 2) {
    // if too nearest collision point, return direct distance
    *distance = boost::geometry::distance(self_poly, nearest_point2d);
    debug_values_.data.at(DBGVAL::FORWARD_OBJ_DISTANCE) = *distance;
    return;
  }

  /* get total distance to collision point */
  double dist_to_point = 0;
  // get distance from self to next nearest point
  dist_to_point += boost::geometry::distance(
    convertPointRosToBoost(self_pose.position),
    convertPointRosToBoost(trajectory.at(1).pose.position));

  // add distance from next self-nearest-point(=idx:0) to prev point of nearest_point_idx
  for (int i = 1; i < nearest_point_idx - 1; i++) {
    dist_to_point +=
      getDistanceFromTwoPoint(trajectory.at(i).pose.position, trajectory.at(i + 1).pose.position);
  }

  // add distance from nearest_collision_point to prev point of nearest_point_idx
  dist_to_point += boost::geometry::distance(
    nearest_point2d, convertPointRosToBoost(trajectory.at(nearest_point_idx - 1).pose.position));

  // subtract base_link to front
  dist_to_point -= baselink2front_;

  // time compensation
  if (param_.use_time_compensation_to_dist) {
    const AC_ROS::builtin_interfaces::msg::Time base_time = trajectory_header.stamp;
    double delay_time = getSecFromDuration(getDuration(base_time, nearest_collision_point_time));
    dist_to_point += prev_target_velocity_ * delay_time;
  }

  *distance = std::max(0.0, dist_to_point);
  debug_values_.data.at(DBGVAL::FORWARD_OBJ_DISTANCE) = *distance;
}

double AdaptiveCruiseController::calcTrajYaw(
  const TrajectoryPoints & trajectory, const int collision_point_idx)
{
  return tf2::getYaw(trajectory.at(collision_point_idx).pose.orientation);
}

bool AdaptiveCruiseController::estimatePointVelocityFromObject(
  const std::shared_ptr<ACRT::autoware_auto_perception_msgs::msg::PredictedObjects> object_ptr,
  const double traj_yaw, const pcl::PointXYZ & nearest_collision_point, double * velocity)
{
  AC_ROS::geometry_msgs::msg::Point nearest_collision_p_ros;
  nearest_collision_p_ros.x = nearest_collision_point.x;
  nearest_collision_p_ros.y = nearest_collision_point.y;
  nearest_collision_p_ros.z = nearest_collision_point.z;

  /* get object velocity, and current yaw */
  bool get_obj = false;
  double obj_vel;
  double obj_yaw;
  const Point collision_point_2d = convertPointRosToBoost(nearest_collision_p_ros);
  for (const auto & obj : object_ptr->objects) {
    const Polygon obj_poly = getPolygon(
      obj.kinematics.initial_pose_with_covariance.pose, obj.shape.dimensions, 0.0,
      param_.object_polygon_length_margin, param_.object_polygon_width_margin);
    if (boost::geometry::distance(obj_poly, collision_point_2d) <= 0) {
      obj_vel = obj.kinematics.initial_twist_with_covariance.twist.linear.x;
      obj_yaw = tf2::getYaw(obj.kinematics.initial_pose_with_covariance.pose.orientation);
      get_obj = true;
      break;
    }
  }

  if (get_obj) {
    *velocity = obj_vel * std::cos(obj_yaw - traj_yaw);
    debug_values_.data.at(DBGVAL::ESTIMATED_VEL_OBJ) = *velocity;
    return true;
  } else {
    return false;
  }
}

bool AdaptiveCruiseController::estimatePointVelocityFromPcl(
  const double traj_yaw, const pcl::PointXYZ & nearest_collision_point,
  const AC_ROS::builtin_interfaces::msg::Time & nearest_collision_point_time, double * velocity)
{
  AC_ROS::geometry_msgs::msg::Point nearest_collision_p_ros;
  nearest_collision_p_ros.x = nearest_collision_point.x;
  nearest_collision_p_ros.y = nearest_collision_point.y;
  nearest_collision_p_ros.z = nearest_collision_point.z;

  /* estimate velocity */
  const double p_dt = getSecFromDuration(getDuration(nearest_collision_point_time, prev_collision_point_time_));

  // if get same pointcloud with previous step,
  // skip estimate process
  if (std::fabs(p_dt) > std::numeric_limits<double>::epsilon()) {
    // valid time check
    if (p_dt < 0 || param_.valid_est_vel_diff_time < p_dt) {
      prev_collision_point_time_ = nearest_collision_point_time;
      prev_collision_point_ = nearest_collision_point;
      prev_collision_point_valid_ = true;
      return false;
    }
    const double p_dx = nearest_collision_point.x - prev_collision_point_.x;
    const double p_dy = nearest_collision_point.y - prev_collision_point_.y;
    const double p_dist = std::hypot(p_dx, p_dy);
    const double p_yaw = std::atan2(p_dy, p_dx);
    const double p_vel = p_dist / p_dt;
    const double est_velocity = p_vel * std::cos(p_yaw - traj_yaw);
    // valid velocity check
    if (est_velocity <= param_.valid_est_vel_min || param_.valid_est_vel_max <= est_velocity) {
      prev_collision_point_time_ = nearest_collision_point_time;
      prev_collision_point_ = nearest_collision_point;
      prev_collision_point_valid_ = true;
      est_vel_que_.clear();
      return false;
    }

    // append new velocity and remove old velocity from que
    registerQueToVelocity(est_velocity, nearest_collision_point_time);
  }

  // calc average(median) velocity from que
  *velocity = getMedianVel(est_vel_que_);
  debug_values_.data.at(DBGVAL::ESTIMATED_VEL_PCL) = *velocity;

  prev_collision_point_time_ = nearest_collision_point_time;
  prev_collision_point_ = nearest_collision_point;
  prev_target_velocity_ = *velocity;
  prev_collision_point_valid_ = true;
  return true;
}

double AdaptiveCruiseController::estimateRoughPointVelocity(double current_vel)
{
  const double p_dt = getSecFromDuration(getDuration(getTimeStampNow(), prev_collision_point_time_));
  if (param_.valid_est_vel_diff_time >= p_dt) {
    // use previous estimated velocity
    return prev_target_velocity_;
  }

  // use current velocity * rough velocity rate
  return current_vel * param_.rough_velocity_rate;
}

bool AdaptiveCruiseController::isObstacleVelocityHigh(const double obj_vel)
{
  bool is_high = false;
  if (prev_obstacle_velocity_judge_to_start_acc_) {
    is_high = obj_vel > param_.obstacle_velocity_thresh_to_stop_acc;
  } else {
    is_high = obj_vel > param_.obstacle_velocity_thresh_to_start_acc;
  }
  prev_obstacle_velocity_judge_to_start_acc_ = is_high;
  return is_high;
}

double AdaptiveCruiseController::calcUpperVelocity(
  const double dist_to_col, const double obj_vel, const double self_vel)
{
  debug_values_.data.at(DBGVAL::ESTIMATED_VEL_FINAL) = obj_vel;
  if (!isObstacleVelocityHigh(obj_vel)) {
    // stop acc by low-velocity obstacle
    InfoLogThrottle(500, "The velocity of forward vehicle is too low. Insert stop line.");
    prev_upper_velocity_ = self_vel;  // reset prev_upper_velocity
    return 0.0;
  }

  const double thresh_dist = calcThreshDistToForwardObstacle(self_vel, obj_vel);
  if (thresh_dist >= dist_to_col) {
    // emergency stop
    DebugLogThrottle(1000, "Forward vehicle is too close. Insert stop line.");
    prev_upper_velocity_ = self_vel;  // reset prev_upper_velocity
    return 0.0;
  }

  const double upper_velocity =
    std::max(1e-01, calcTargetVelocityByPID(self_vel, dist_to_col, obj_vel));
  const double lowpass_upper_velocity =
    lowpass_filter(upper_velocity, prev_upper_velocity_, param_.lowpass_gain_);
  prev_upper_velocity_ = lowpass_upper_velocity;
  debug_values_.data.at(DBGVAL::UPPER_VEL) = lowpass_upper_velocity;
  return lowpass_upper_velocity;
}

double AdaptiveCruiseController::calcThreshDistToForwardObstacle(
  const double current_vel, const double obj_vel)
{
  const double current_vel_min = std::max(1.0, std::fabs(current_vel));
  const double obj_vel_min = std::max(0.0, obj_vel);
  const double minimum_distance = param_.min_dist_stop;
  const double idling_distance = current_vel_min * param_.emergency_stop_idling_time;
  const double braking_distance =
    (-1.0 * current_vel_min * current_vel_min) / (2.0 * param_.emergency_stop_acceleration);
  const double obj_braking_distance =
    (-1.0 * obj_vel_min * obj_vel_min) / (2.0 * param_.obstacle_emergency_stop_acceleration);

  return minimum_distance + std::max(
                              0.0, idling_distance + braking_distance -
                                     obj_braking_distance * param_.consider_obj_velocity);
}

double AdaptiveCruiseController::calcBaseDistToForwardObstacle(
  const double current_vel, const double obj_vel)
{
  const double obj_vel_min = std::max(0.0, obj_vel);
  const double minimum_distance = param_.min_dist_standard;
  const double idling_distance = current_vel * param_.standard_idling_time;
  const double braking_distance =
    (-1.0 * current_vel * current_vel) / (2.0 * param_.min_standard_acceleration);
  const double obj_braking_distance =
    (-1.0 * obj_vel_min * obj_vel_min) / (2.0 * param_.obstacle_min_standard_acceleration);
  return minimum_distance + std::max(
                              0.0, idling_distance + braking_distance -
                                     obj_braking_distance * param_.consider_obj_velocity);
}

double AdaptiveCruiseController::calcTargetVelocity_P(
  const double target_dist, const double current_dist)
{
  const double diff_dist = current_dist - target_dist;
  double add_vel_p;
  if (diff_dist >= 0) {
    add_vel_p = diff_dist * param_.p_coeff_pos;
  } else {
    add_vel_p = diff_dist * param_.p_coeff_neg;
  }
  return add_vel_p;
}

double AdaptiveCruiseController::calcTargetVelocity_I(
  [[maybe_unused]] const double target_dist, [[maybe_unused]] const double current_dist)
{
  // not implemented
  return 0.0;
}

double AdaptiveCruiseController::calcTargetVelocity_D(
  const double target_dist, const double current_dist)
{
  if (getSecFromTimeStamp(getTimeStampNow()) - prev_target_vehicle_time_ >= param_.d_coeff_valid_time) {
    // invalid time(prev is too old)
    return 0.0;
  }

  double diff_vel = (target_dist - prev_target_vehicle_dist_) /
                    (getSecFromTimeStamp(getTimeStampNow()) - prev_target_vehicle_time_);

  if (std::fabs(diff_vel) >= param_.d_coeff_valid_diff_vel) {
    // invalid(discontinuous) diff_vel
    return 0.0;
  }

  double add_vel_d = 0;

  add_vel_d = diff_vel;
  if (add_vel_d >= 0) {
    diff_vel *= param_.d_coeff_pos;
  }
  if (add_vel_d < 0) {
    diff_vel *= param_.d_coeff_neg;
  }
  add_vel_d = boost::algorithm::clamp(add_vel_d, -param_.d_max_vel_norm, param_.d_max_vel_norm);

  // add buffer
  prev_target_vehicle_dist_ = current_dist;
  prev_target_vehicle_time_ = getSecFromTimeStamp(getTimeStampNow());

  return add_vel_d;
}

double AdaptiveCruiseController::calcTargetVelocityByPID(
  const double current_vel, const double current_dist, const double obj_vel)
{
  const double target_dist = calcBaseDistToForwardObstacle(current_vel, obj_vel);
  DebugLogStream("[adaptive cruise control] target_dist" << target_dist);

  const double add_vel_p = calcTargetVelocity_P(target_dist, current_dist);
  //** I is not implemented **
  const double add_vel_i = calcTargetVelocity_I(target_dist, current_dist);
  const double add_vel_d = calcTargetVelocity_D(target_dist, current_dist);

  double target_vel = current_vel + add_vel_p + add_vel_i + add_vel_d;
  debug_values_.data.at(DBGVAL::CURRENT_VEL) = current_vel;
  debug_values_.data.at(DBGVAL::UPPER_VEL_P) = add_vel_p;
  debug_values_.data.at(DBGVAL::UPPER_VEL_I) = add_vel_i;
  debug_values_.data.at(DBGVAL::UPPER_VEL_D) = add_vel_d;
  debug_values_.data.at(DBGVAL::UPPER_VEL_RAW) = target_vel;
  return target_vel;
}

void AdaptiveCruiseController::insertMaxVelocityToPath(
  const AC_ROS::geometry_msgs::msg::Pose self_pose, const double current_vel, const double target_vel,
  const double dist_to_collision_point, TrajectoryPoints * output_trajectory)
{
  // plus distance from self to next nearest point
  double dist = dist_to_collision_point;
  double dist_to_first_point = 0.0;
  if (output_trajectory->size() > 1) {
    dist_to_first_point = boost::geometry::distance(
      convertPointRosToBoost(self_pose.position),
      convertPointRosToBoost(output_trajectory->at(1).pose.position));
  }
  dist += dist_to_first_point;

  double margin_to_insert = dist_to_collision_point * param_.margin_rate_to_change_vel;
  // accel = (v_after^2 - v_before^2 ) / 2x
  double target_acc = (std::pow(target_vel, 2) - std::pow(current_vel, 2)) / (2 * margin_to_insert);

  const double clipped_acc = boost::algorithm::clamp(
    target_acc, param_.min_standard_acceleration, param_.max_standard_acceleration);
  double pre_vel = current_vel;
  double total_dist = 0.0;
  for (size_t i = 1; i < output_trajectory->size(); i++) {
    // calc velocity of each point by gradient deceleration
    const auto current_p = output_trajectory->at(i);
    const auto prev_p = output_trajectory->at(i - 1);
    const double p_dist = getDistanceFromTwoPoint(current_p.pose.position, prev_p.pose.position);
    total_dist += p_dist;
    if (current_p.longitudinal_velocity_mps > target_vel && total_dist >= 0) {
      double next_pre_vel;
      if (std::fabs(clipped_acc) < 1e-05) {
        next_pre_vel = pre_vel;
      } else {
        // v_after = sqrt (2x*accel + v_before^2)
        next_pre_vel = std::sqrt(2 * p_dist * clipped_acc + std::pow(pre_vel, 2));
      }
      if (target_acc >= 0) {
        next_pre_vel = std::min(next_pre_vel, target_vel);
      } else {
        next_pre_vel = std::max(next_pre_vel, target_vel);
      }

      if (total_dist >= margin_to_insert) {
        const double max_velocity = std::max(target_vel, next_pre_vel);
        if (output_trajectory->at(i).longitudinal_velocity_mps > max_velocity) {
          output_trajectory->at(i).longitudinal_velocity_mps = max_velocity;
        }
      }
      pre_vel = next_pre_vel;
    }
  }
}

void AdaptiveCruiseController::calcTargetAccByFev(const double current_vel,const double dist_to_collision_point,TrajectoryPoints * output_trajectory,const double obj_vel,
    const double object_a,const double cutin_a, bool doCutIn, std::vector<double> & debugResult,double external_velocity_limit_)
{
    double ACC_a;
    double s_init_ = 5.0;
    double idle_time_ = 3.0;
    double a = 2;
    double b = 2;
    double a_free = a;
    double IIDM_a = a;
    double exp_distance_ = s_init_ + std::max(0.0, current_vel * idle_time_ + current_vel * (current_vel - obj_vel)/std::sqrt(4 * a * b));
    double z = exp_distance_ / dist_to_collision_point;
    double road_velocity = output_trajectory->at(1).longitudinal_velocity_mps;
    double exp_velocity = std::max(std::min(road_velocity,external_velocity_limit_),0.1);

    if(current_vel < exp_velocity){
        a_free = a * (1 - std::pow( current_vel/ exp_velocity , 4));
        if( z >= 1 ){
            IIDM_a = a * (1 - std::pow(z,2));
        }else{
            IIDM_a = a_free * (1 - std::pow(z,(2*a / a_free)));
        }
    }else{
        a_free = -b * (1 - std::pow( exp_velocity/current_vel , a*4/b));
        if( z >= 1){
            IIDM_a = a_free + a * (1 - std::pow(z,2));
        }else{
            IIDM_a = a_free ;
        }
    }

    // * CAH
    double CAH_a = 0.0;
    double OUT_a = 0.0;
    double a_obj = object_a ;
    double a_temp = (obj_vel - current_vel) < 0.0 ? ( current_vel - obj_vel ) * ( current_vel - obj_vel ) / (2.0 * dist_to_collision_point) : 0 ;
    if((current_vel - obj_vel) * obj_vel <= -2.0 * dist_to_collision_point * std::min(2.0, a_obj)){
        // std::cout<< " CAH if "<<std::endl;
        CAH_a = (current_vel * current_vel * std::min(2.0, a_obj)) / ( obj_vel * obj_vel - 2.0 * dist_to_collision_point * std::min(2.0, a_obj));
    }else{
        // std::cout<< " CAH else "<<std::endl;
        CAH_a = std::min(2.0, a_obj) - a_temp;
    }

    double c = 0.01;
    if(IIDM_a >= CAH_a){
        OUT_a = IIDM_a;
    }else{
        OUT_a = (1 - c)*IIDM_a + c * ( CAH_a + b * tanh((IIDM_a - CAH_a)/b));
    }
    // * map
    if(doCutIn){
      // 判断 OUT_a 是否为 NaN，如果是，则返回 NaN
      // TODO: 后续添加除0保护，此处的NAN值会使得后续acc模块对轨迹点的处理失效
      if (std::isnan(OUT_a)) {
        ACC_a = std::numeric_limits<double>::quiet_NaN();
      }else{
        ACC_a = std::max(OUT_a,cutin_a);
      }
    }else{
      ACC_a = OUT_a;
    }

    debugResult[0] = IIDM_a;
    debugResult[1] = CAH_a;
    debugResult[2] = cutin_a;
    debugResult[3] = ACC_a;
    debugResult[4] = OUT_a;
    debugResult[5] = exp_distance_;
    debugResult[6] = exp_velocity;
    debugResult[7] = current_vel;
    debugResult[8] = dist_to_collision_point;
}

/**
 * @brief 
 *
 * @param self_pose
 * @param current_vel
 * @param target_vel  PID 计算的速度
 * @param dist_to_collision_point  障碍物所在距离
 * @param output_trajectory
 * @param obj_vel 障碍物速度
 */
void AdaptiveCruiseController::insertMaxVelocityToPathByFev(
    const AC_ROS::geometry_msgs::msg::Pose self_pose, const double current_vel, const double target_vel,
    const double dist_to_collision_point, TrajectoryPoints * output_trajectory, const double obj_vel,double object_a, double cutin_a, bool & need_to_stop, bool doCutIn,double external_velocity_limit_)
{
  // plus distance from self to next nearest point
  double dist = std::max(dist_to_collision_point, 0.0);
  // dist = std::max(dist, 2.0); // 1102 对于检测的异常，如果发现障碍物的索引小于本车的索引，则认为是感知异常
  double dist_to_first_point = 0.0;
  if (output_trajectory->size() > 1) {
      dist_to_first_point = boost::geometry::distance(
        convertPointRosToBoost(self_pose.position),
        convertPointRosToBoost(output_trajectory->at(1).pose.position));
  }
  dist += dist_to_first_point; // *  dist_to_first_point 车辆当前位置对应里程 到起点  dist障碍物到起始点的里程
  
  // double margin_to_insert = dist_to_collision_point * param_.margin_rate_to_change_vel;
  // accel = (v_after^2 - v_before^2 ) / 2x
  // TODO target_acc  替换为 out_a
  // double target_acc = (std::pow(target_vel, 2) - std::pow(current_vel, 2)) / (2 * margin_to_insert);
  // double target_acc = out_a;
  // ！ 将计算的 target_acc 在 [-1 0.5] 之间找最接近的值，即：  将a限制在这个范围内 ==> clipped_acc
  // const double clipped_acc = boost::algorithm::clamp(
  //     target_acc, param_.min_standard_acceleration, param_.max_standard_acceleration);
  double pre_vel = current_vel;
  double pre_dist_to_collision_point = dist_to_collision_point;//veh obj dist
  double total_dist = 0.0;
  bool debug = false;
  // close  map acc
  // // cutin_a = -999.99;
  double predict_vel = current_vel;

  // 对于倒车的轨迹，直接在障碍物后面赋值为0，之前的位置赋值为轨迹速度。
  bool is_driving_forward = true;
  for (size_t i = 0; i < output_trajectory->size() - 1; ++i) {
    // 增加 is_driving_forward 判定轨迹是倒车
    if (output_trajectory->at(i).longitudinal_velocity_mps < 0 ) {
      is_driving_forward = false;
      break;
    }
  }

  if(is_driving_forward){

    // 对于低速障碍物，停车处理
    if(obj_vel <= 1.0){
        // if(dist > 6.0){
        //   dist = dist - 5.0;
        // }
        need_to_stop = true;
      }
    

      // std::cout<<"@@@ 当前轨迹是正向的 @@@ "<<std::endl;
      // ===============================================
      //             当前轨迹是正向的
      // ===============================================
    // * for debug
    // std::vector<double> ACC_v;
    // std::vector<double> ACC_a;
    // std::vector<double> ACC_dummy_s;
    double clipped_acc;
    // std::cout << " @@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@ "<<std::endl;
    // * 里程差都是 0.1
    // std::cout << " ^^^^  dist_to_first_point   "<<dist_to_first_point<<"    dist   "<<dist<<std::endl;
    for (size_t i = 1; i < output_trajectory->size(); i++) {
        // calc velocity of each point by gradient deceleration
        const auto current_p = output_trajectory->at(i);
        const auto prev_p = output_trajectory->at(i - 1);
        const double p_dist = getDistanceFromTwoPoint(current_p.pose.position, prev_p.pose.position);
        total_dist += p_dist; // * 叠加两点之间的距离
        // * dist_to_first_point 车辆当前位置对应里程   dist障碍物到起始点的里程  total_dist 当前遍历点的里程
        if((total_dist > dist_to_first_point) && (total_dist < dist)){
          std::vector<double> debugResult(9,0.0);
          calcTargetAccByFev(pre_vel,pre_dist_to_collision_point,output_trajectory,obj_vel,object_a,cutin_a,doCutIn,debugResult,external_velocity_limit_);
          auto out_a = debugResult[3];
          // if(std::abs(debugResult[3] - debugResult[0]) >= 0.01){
              // std::cout<<" !!!!!!! did not use IDM !!!  dist is ==> "<< total_dist - dist_to_first_point <<std::endl;
              // std::cout<<" IIDM_a       ==> "<<  debugResult[0]<<std::endl;
              // std::cout<<" CAH_a        ==> "<<  debugResult[1]<<std::endl;
              // std::cout<<" cutin_a      ==> "<<  debugResult[2]<<std::endl;
              // std::cout<<" ACC_a        ==> "<<  debugResult[3]<<std::endl;
              // std::cout<<" OUT_a        ==> "<<  debugResult[4]<<std::endl;
              // std::cout<<"exp_distance_  ==> "<< debugResult[5]<<std::endl;
              // std::cout<<"exp_velocity  ==> "<< debugResult[6]<<std::endl;
              // std::cout<<"current_vel   ==> "<< debugResult[7]<<std::endl;
              // std::cout<<"dist_to_collision_point ==> "<< debugResult[8]<<std::endl;
          // }
          // * ===========================================================================================================
          // * debugResult.push_back(IIDM_a);
          // * debugResult.push_back(CAH_a);
          // * debugResult.push_back(cutin_a);
          // * debugResult.push_back(ACC_a);

          if(debug){
            std::vector<double> debugResult(9,0.0);
            calcTargetAccByFev(pre_vel,pre_dist_to_collision_point,output_trajectory,obj_vel,object_a,cutin_a,doCutIn,debugResult,external_velocity_limit_);
            // std::cout<<"======================= PID VS IIDM ======================="<<std::endl;
            // double IIDM_velocity = std::pow(pre_vel, 2) + 2 * out_a * p_dist;
            // double target_vel_IIDM = std::sqrt(std::max(0.0,IIDM_velocity)); // 原因在于速度是负值
            // TODO 之后的点若计算出的速度是小于某个值，则设置为0  
            // double exp_distance = 5.0 + std::max(0.0, pre_vel * 3.0 + pre_vel * (pre_vel - obj_vel)/std::sqrt(4 * 2 * 2));
            // std::cout<<"pre_vel       ==> "<< pre_vel<<std::endl;
            // std::cout<<"obj_vel       ==> "<< obj_vel<<std::endl;
            // std::cout<<"exp_distance  ==> "<< exp_distance<<std::endl;
            // std::cout<<"external_velocity_limit_ ==> "<<external_velocity_limit_<<std::endl;
            // std::cout<<"dis           ==> "<<pre_dist_to_collision_point<<std::endl;
            // std::cout<<"PID           ==> "<<target_vel<<std::endl;
            InfoLog(" PID           ==>  %f", target_vel);
            // std::cout<<"Final V       ==> "<< target_vel_IIDM<<std::endl;
            // std::cout<<"IIDM_a        ==> "<< debugResult[0]<<std::endl;
            // std::cout<<"CAH_a         ==> "<< debugResult[1]<<std::endl;
            // std::cout<<"cutin_a       ==> "<< debugResult[2]<<std::endl;
            // std::cout<<"doCutIn       ==> "<< doCutIn<<std::endl;
            // std::cout<<"ACC_a         ==> "<< debugResult[3]<<std::endl;
            // std::cout<<"out_a         ==> "<< debugResult[4]<<std::endl;
            // std::cout<<"exp_distance_               ==> "<< debugResult[5]<<std::endl;
            // std::cout<<"exp_velocity                ==> "<< debugResult[6]<<std::endl;
            // std::cout<<"current_vel                 ==> "<< debugResult[7]<<std::endl;
            // std::cout<<"dist_to_collision_point     ==> "<< debugResult[8]<<std::endl;
            // std::cout<<"p_dist to traj begin        ==> "<< dist_to_first_point <<std::endl;
            // std::cout<<"i      to traj begin        ==> "<< i <<std::endl;

            // std::cout<<" Error :: !!!!!!!!!!!!!!!!  before pub !!!!!!!!!!!!!!!! "<<std::endl;
            ACRT::std_msgs::msg::Float64 IIDM_;
            ACRT::std_msgs::msg::Float64 CAH_;
            ACRT::std_msgs::msg::Float64 cutin_;
            ACRT::std_msgs::msg::Float64 ACC_;
            ACRT::std_msgs::msg::Float64 out_;
            IIDM_.data = debugResult[0];
            CAH_.data = debugResult[1];
            cutin_.data = debugResult[2];
            ACC_.data = debugResult[3];
            out_.data = debugResult[4];
            m_iIDMa_pubProvider.sendEvent(&IIDM_);
            m_cAHa_pubProvider.sendEvent(&CAH_);
            m_cutina_pubProvider.sendEvent(&cutin_);
            m_aCCa_pubProvider.sendEvent(&ACC_);
            m_outa_pubProvider.sendEvent(&out_);
            ACRT::std_msgs::msg::Float64 doCutin_;
            // 若是超界cutin 2 -2 else -2
            if(doCutIn){
                doCutin_.data = 2.0;
            }else{
                doCutin_.data = -2.0;
            }
            m_doCutin_pubProvider.sendEvent(&doCutin_);

            debug = false;
            // std::cout<<" =============================== PID Vs IIDM end =============================== "<<std::endl;
              
          }
          // * ==============================================================================
          // * TODO 增加限制 修改参数
          clipped_acc = boost::algorithm::clamp(out_a,-3.5, 2.0);
          // clipped_acc = out_a;

          // if (clipped_acc<=0.0 && pre_vel <= 1.1*obj_vel){
          //     output_trajectory->at(i).longitudinal_velocity_mps = obj_vel;
          //     output_trajectory->at(i).acceleration_mps2 = clipped_acc;
          //     continue;
          // }
          // * 推导下一拍的预测速度
          // TODO 之后的点若计算出的速度是小于某个值，则设置为0
          auto temp_velocity = std::pow(pre_vel, 2) + 2 * clipped_acc * p_dist;
          predict_vel = std::sqrt(std::max(temp_velocity, 0.0));
          // * 对于求出的速度如果太小，直接设置为0
          // if(predict_vel < 0.2){
          //   predict_vel = 0.0;
          // }

          if(predict_vel < output_trajectory->at(i).longitudinal_velocity_mps){
              output_trajectory->at(i).longitudinal_velocity_mps = predict_vel;
              output_trajectory->at(i).acceleration_mps2 = clipped_acc;
          }
          // * 障碍物恒速模型
          // pre_dist_to_collision_point += obj_vel * (target_vel - pre_vel)/clipped_acc - p_dist;
          // * 障碍物加速模型
          pre_dist_to_collision_point += obj_vel * (predict_vel - pre_vel)/clipped_acc + 0.5 * object_a * std::pow((predict_vel - pre_vel)/clipped_acc,2) - p_dist;
          pre_vel = predict_vel;
        }

        if (total_dist >= dist && current_p.longitudinal_velocity_mps > predict_vel && total_dist >= 0) {
            // TODO 对于0速障碍物之后的点， 速度赋值为0 a=0
            // TODO 增加 need to stop
            if(obj_vel <= 1.0){
                output_trajectory->at(i).longitudinal_velocity_mps = 0.0;
                output_trajectory->at(i).acceleration_mps2 = 0.0;
            }
            // TODO 增加距离限制，设置为到达定障碍物的距离，不推导完整路径长度， 对于推导距离之后的速度，赋最后点的速度， a 赋值为0 ？？这里是使用推导的速度还是赋值障碍物速度更合适一些？这两个值有什么区别吗？
            if(output_trajectory->at(i).longitudinal_velocity_mps > predict_vel){
                output_trajectory->at(i).longitudinal_velocity_mps = predict_vel;
                output_trajectory->at(i).acceleration_mps2 = 0.0;
            }
        }
    }
  }
  else{
    // ===============================================================
    //                      当前轨迹是反向的
    // ===============================================================
    // std::cout<<" @@@ 当前轨迹是反向的 @@@ "<<std::endl;
    need_to_stop = true;
    // for (size_t i = 1; i < output_trajectory->size(); i++) {
    //   // calc velocity of each point by gradient deceleration
    //   const auto current_p = output_trajectory->at(i);
    //   const auto prev_p = output_trajectory->at(i - 1);
    //   const double p_dist = getDistanceFromTwoPoint(current_p.pose.position, prev_p.pose.position);
    //   total_dist += p_dist; // * 叠加两点之间的距离
    //   // *  dist_to_first_point 车辆当前位置对应里程   dist障碍物到起始点的里程  total_dist 当前遍历点的里程
    //   if(total_dist > dist_to_first_point && total_dist < dist){
    //     // do nothing
    //   }
    //   if (total_dist >= dist && total_dist >= 0) {
    //     // TODO 对于0速障碍物之后的点， 速度赋值为0 a=0
    //     // TODO 增加 need to stop
    //     output_trajectory->at(i).longitudinal_velocity_mps = 0.0;
    //     output_trajectory->at(i).acceleration_mps2 = 0.0;
    //   }
    // }
  }
}


void AdaptiveCruiseController::registerQueToVelocity(
  const double vel, const AC_ROS::builtin_interfaces::msg::Time & vel_time)
{
  // remove old msg from que
  std::vector<int> delete_idxs;
  for (size_t i = 0; i < est_vel_que_.size(); i++) {
    if (getSecFromTimeStamp(getTimeStampNow()) - est_vel_que_.at(i).header.stamp.sec > param_.valid_vel_que_time) {
      delete_idxs.push_back(i);
    }
  }
  for (int delete_idx = delete_idxs.size() - 1; 0 <= delete_idx; --delete_idx) {
    est_vel_que_.erase(est_vel_que_.begin() + delete_idxs.at(delete_idx));
  }

  // append new que
  ACRT::nav_msgs::msg::Odometry new_vel;
  new_vel.header.stamp = vel_time;
  new_vel.twist.twist.linear.x = vel;
  est_vel_que_.emplace_back(new_vel);
}

double AdaptiveCruiseController::getMedianVel(const std::vector<ACRT::nav_msgs::msg::Odometry> vel_que)
{
  if (vel_que.size() == 0) {
    WarnLogStream("size of vel que is 0. Something has wrong.");
    return 0.0;
  }

  std::vector<double> raw_vel_que;
  for (const auto & vel : vel_que) {
    raw_vel_que.emplace_back(vel.twist.twist.linear.x);
  }

  double med_vel;
  if (raw_vel_que.size() % 2 == 0) {
    size_t med1 = (raw_vel_que.size()) / 2 - 1;
    size_t med2 = (raw_vel_que.size()) / 2;
    std::nth_element(raw_vel_que.begin(), raw_vel_que.begin() + med1, raw_vel_que.end());
    const double vel1 = raw_vel_que[med1];
    std::nth_element(raw_vel_que.begin(), raw_vel_que.begin() + med2, raw_vel_que.end());
    const double vel2 = raw_vel_que[med2];
    med_vel = (vel1 + vel2) / 2;
  } else {
    size_t med = (raw_vel_que.size() - 1) / 2;
    std::nth_element(raw_vel_que.begin(), raw_vel_que.begin() + med, raw_vel_que.end());
    med_vel = raw_vel_que[med];
  }

  return med_vel;
}

double AdaptiveCruiseController::lowpass_filter(
  const double current_value, const double prev_value, const double gain)
{
  return gain * prev_value + (1.0 - gain) * current_value;
}

void AdaptiveCruiseController::declareParams()
{
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_use_object_to_estimate_vel"});
  param_.use_object_to_est_vel = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_use_pcl_to_estimate_vel"});
  param_.use_pcl_to_est_vel = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_consider_obj_velocity"});
  param_.consider_obj_velocity = csValue;

  /* parameter for acc */
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_obstacle_velocity_thresh_to_start_acc"});
  param_.obstacle_velocity_thresh_to_start_acc = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_obstacle_velocity_thresh_to_stop_acc"});
  param_.obstacle_velocity_thresh_to_stop_acc = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_emergency_stop_acceleration"});
  param_.emergency_stop_acceleration = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_obstacle_emergency_stop_acceleration"});
  param_.obstacle_emergency_stop_acceleration = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_emergency_stop_idling_time"});
  param_.emergency_stop_idling_time = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_min_dist_stop"});
  param_.min_dist_stop = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_max_standard_acceleration"});
  param_.max_standard_acceleration = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_min_standard_acceleration"});
  param_.min_standard_acceleration = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_standard_idling_time"});
  param_.standard_idling_time = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_min_dist_standard"});
  param_.min_dist_standard = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_obstacle_min_standard_acceleration"});
  param_.obstacle_min_standard_acceleration = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_margin_rate_to_change_vel"});
  param_.margin_rate_to_change_vel = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_use_time_compensation_to_calc_distance"});
  param_.use_time_compensation_to_dist = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_lowpass_gain_of_upper_velocity"});
  param_.lowpass_gain_ = csValue;

  /* parameter for pid in acc */
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_p_coefficient_positive"});
  param_.p_coeff_pos = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_p_coefficient_negative"});
  param_.p_coeff_neg = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_d_coefficient_positive"});
  param_.d_coeff_pos = csValue;
  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_d_coefficient_negative"});
  param_.d_coeff_neg = csValue;

  /* parameter for speed estimation of obstacle */
  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_object_polygon_length_margin"});
  param_.object_polygon_length_margin = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_object_polygon_width_margin"});
  param_.object_polygon_width_margin = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_valid_estimated_vel_diff_time"});
  param_.valid_est_vel_diff_time = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_valid_vel_que_time"});
  param_.valid_vel_que_time = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_valid_estimated_vel_max"});
  param_.valid_est_vel_max = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_valid_estimated_vel_min"});
  param_.valid_est_vel_min = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_thresh_vel_to_stop"});
  param_.thresh_vel_to_stop = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_use_rough_velocity_estimation"});
  param_.use_rough_est_vel = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "adaptive_cruise_control_rough_velocity_rate"});
  param_.rough_velocity_rate = csValue;
}
}  // namespace motion_planning
