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

#include "obstacle_avoidance_planner/eb_path_optimizer.h"

#include "obstacle_avoidance_planner/utils/utils.h"

#include "geometry_msgs.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <vector>
EBPathOptimizer::EBPathOptimizer(const int eb_size)
  : is_showing_debug_info_(false),
    epsilon_(1e-8),
    qp_param_(QPParam{}),
    traj_param_(TrajectoryParam{}),
    eb_param_(EBParam{}),
    vehicle_param_(VehicleParam{})
{
  const Eigen::MatrixXd P = makePMatrix(eb_size);

  default_a_matrix_ = makeAMatrix(eb_size);
  // std::cout << "MatrixXd size " << eb_size << std::endl;
  const int num_points = eb_size;
  const std::vector<double> q(num_points * 2, 0.0);
  const std::vector<double> lower_bound(num_points * 2, 0.0);
  const std::vector<double> upper_bound(num_points * 2, 0.0);

  freespace_osqp_solver_ptr_ = std::make_unique<autoware::common::osqp::OSQPInterface>(
    P, default_a_matrix_, q, lower_bound, upper_bound, 1.0e-8);

  freespace_osqp_solver_ptr_->updateEpsRel(1.0e-10);

  freespace_osqp_solver_ptr_->updateMaxIter(10000);


}
EBPathOptimizer::EBPathOptimizer(
  const bool is_showing_debug_info, const TrajectoryParam & traj_param, const EBParam & eb_param,
  const VehicleParam & vehicle_param)
: is_showing_debug_info_(is_showing_debug_info),
  epsilon_(1e-8),
  qp_param_(eb_param.qp_param),
  traj_param_(traj_param),
  eb_param_(eb_param),
  vehicle_param_(vehicle_param)
{
  const Eigen::MatrixXd p = makePMatrix();
  default_a_matrix_ = makeAMatrix();

  const int num_points = eb_param_.num_sampling_points_for_eb;
  const std::vector<double> q(num_points * 2, 0.0);
  const std::vector<double> lower_bound(num_points * 2, 0.0);
  const std::vector<double> upper_bound(num_points * 2, 0.0);

  osqp_solver_ptr_ = std::make_unique<autoware::common::osqp::OSQPInterface>(
    p, default_a_matrix_, q, lower_bound, upper_bound, qp_param_.eps_abs);
  osqp_solver_ptr_->updateEpsRel(qp_param_.eps_rel);
  osqp_solver_ptr_->updateMaxIter(qp_param_.max_iteration);
}

// make positive semidefinite matrix for objective function
// reference: https://ieeexplore.ieee.org/document/7402333
Eigen::MatrixXd EBPathOptimizer::makePMatrix()
{
  const int num_points = eb_param_.num_sampling_points_for_eb;

  Eigen::MatrixXd P = Eigen::MatrixXd::Zero(num_points * 2, num_points * 2);
  for (int r = 0; r < num_points * 2; ++r) {
    for (int c = 0; c < num_points * 2; ++c) {
      if (r == c) {
        P(r, c) = 6.0;
      } else if (std::abs(c - r) == 1) {
        P(r, c) = -4.0;
      } else if (std::abs(c - r) == 2) {
        P(r, c) = 1.0;
      } else {
        P(r, c) = 0.0;
      }
    }
  }
  // std::cout << "Matrix P:" << std::endl;
  for (int i = 0; i < P.rows(); ++i) {
    for (int j = 0; j < P.cols(); ++j) {
      // std::cout << P(i, j) << " ";
    }
    // std::cout << std::endl;
  }
  return P;
}

// add for freespace optimization
Eigen::MatrixXd EBPathOptimizer::makePMatrix(int eb_size)
{
  const int num_points = eb_size;

  Eigen::MatrixXd P = Eigen::MatrixXd::Zero(num_points * 2, num_points * 2);
  for (int r = 0; r < num_points * 2; ++r) {
    for (int c = 0; c < num_points * 2; ++c) {
      if (r == c) {
        P(r, c) = 6.0;
      } else if (std::abs(c - r) == 1) {
        P(r, c) = -4.0;
      } else if (std::abs(c - r) == 2) {
        P(r, c) = 1.0;
      } else {
        P(r, c) = 0.0;
      }
    }
  }
  return P;
}


// add for freespace optimization
Eigen::MatrixXd EBPathOptimizer::makeAMatrix(int eb_size)
{
  const int num_points = eb_size;

  Eigen::MatrixXd A = Eigen::MatrixXd::Identity(num_points * 2, num_points * 2);
  for (int i = 0; i < num_points * 2; ++i) {
    if (i < num_points) {
      A(i, i + num_points) = 1.0;
    } else {
      A(i, i - num_points) = 1.0;
    }
  }
  return A;
}


// make default linear constrain matrix
Eigen::MatrixXd EBPathOptimizer::makeAMatrix()
{
  const int num_points = eb_param_.num_sampling_points_for_eb;

  Eigen::MatrixXd A = Eigen::MatrixXd::Identity(num_points * 2, num_points * 2);
  for (int i = 0; i < num_points * 2; ++i) {
    if (i < num_points) {
      A(i, i + num_points) = 1.0;
    } else {
      A(i, i - num_points) = 1.0;
    }
  }
  return A;
}

boost::optional<std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>>
EBPathOptimizer::getEBTrajectory(
  const AC_ROS::geometry_msgs::msg::Pose & ego_pose, const AC_ROS::autoware_auto_planning_msgs::msg::Path & path,
  const std::unique_ptr<Trajectories> & prev_trajs, const double current_ego_vel,
  DebugData & debug_data)
{
  stop_watch_.tic(__func__);

  current_ego_vel_ = current_ego_vel;

  // get candidate points for optimization
  // decide fix or non fix, might not required only for smoothing purpose
  const CandidatePoints candidate_points =
    getCandidatePoints(ego_pose, path.points, prev_trajs, debug_data);
  if (candidate_points.fixed_points.empty() && candidate_points.non_fixed_points.empty()) {
    if (is_showing_debug_info_) {
      InfoLog("[EBPathOptimizer]: return boost::none since empty candidate points");
    }
    return boost::none;
  }

  // get optimized smooth points with elastic band
  const auto eb_traj_points = getOptimizedTrajectory(path, candidate_points, debug_data);
  if (!eb_traj_points) {
    if (is_showing_debug_info_) {
      InfoLog("[EBPathOptimizer]: return boost::none since smoothing failed");
    }
    return boost::none;
  }

  debug_data.msg_stream << "      " << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n";
  return eb_traj_points;
}

boost::optional<std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>>
EBPathOptimizer::getOptimizedTrajectory(
  const AC_ROS::autoware_auto_planning_msgs::msg::Path & path, const CandidatePoints & candidate_points,
  DebugData & debug_data)
{
  stop_watch_.tic(__func__);

  // get constrain rectangles around each point
  // 获取所有约束点，包括固定点和非固定点，就是要完整的插入
  auto full_points = candidate_points.fixed_points;
  full_points.insert(
    full_points.end(), candidate_points.non_fixed_points.begin(),
    candidate_points.non_fixed_points.end());

  // interpolate points for logic purpose
  // 对轨迹进行插值，以便逻辑处理 0.6 = 1.0 # delta arc length when optimizing[m] When the value is around 1.0, overshoot at the corner happens.
  std::vector<AC_ROS::geometry_msgs::msg::Point> interpolated_points =
    interpolation_utils::getInterpolatedPoints(full_points, eb_param_.delta_arc_length_for_eb);
  // 如果插值点为空，则返回boost::none
  if (interpolated_points.empty()) {
    return boost::none;
  }

  // clip interpolated points with the length of path
  // 根据路径长度裁剪插值点 enable_clipping_fixed_traj false
  if (traj_param_.enable_clipping_fixed_traj) {
    if (path.points.size() < 2) {
      return boost::none;
    }
    const auto interpolated_poses =
      points_utils::convertToPosesWithYawEstimation(interpolated_points);
    // 发送插值点与路径终点之间一个点索引的段索引
    const auto interpolated_points_end_seg_idx = motion_utils::findNearestSegmentIndex(
      interpolated_poses, path.points.back().pose, 3.0, 0.785);
    // 如果找到有效的索引，则剪裁插值点
    if (interpolated_points_end_seg_idx) {
      interpolated_points = std::vector<AC_ROS::geometry_msgs::msg::Point>(
        interpolated_points.begin(),
        interpolated_points.begin() + interpolated_points_end_seg_idx.get());
    }
  }

  debug_data.interpolated_points = interpolated_points;
  // number of optimizing points
  // 优化轨迹点数 95 修改时去除
  const int farthest_idx = std::min(
    (eb_param_.num_sampling_points_for_eb - 1), static_cast<int>(interpolated_points.size() - 1));
  // number of fixed points in interpolated_points
  // 计算插值点中固定点的数量
  const int num_fixed_points =
    getNumFixedPoints(candidate_points.fixed_points, interpolated_points, farthest_idx);
  // TODO(murooka) try this printing. something may be wrong
  // std::cerr << num_fixed_points << std::endl;

  // consider straight after `straight_line_idx` and then tighten space for optimization after
  // `straight_line_idx`
  // 考虑在‘straight_line_idx’之后的直线，并在之后收紧优化空间，这个看一下，是否需要关闭
  const int straight_line_idx =
    getStraightLineIdx(interpolated_points, farthest_idx, debug_data.straight_points);

  // if `farthest_idx` is lower than `number_of_sampling_points`, duplicate the point at the end of
  // `interpolated_points`
  // This aims for using hotstart by not changing the size of matrix
  // 如果farthest_idx小于number_of_sampling_points，则复制插值点的最后一个点
  // 这样做的目的是通过不改变矩阵的大小来使用热启动
  std::vector<AC_ROS::geometry_msgs::msg::Point> padded_interpolated_points =
    getPaddedInterpolatedPoints(interpolated_points, farthest_idx);
  

  // 获取约束矩形向量，以 0，0.1，0.05 生成矩形，用于计算QP的约束条件，对应就是点能影响多少
  const auto rectangles = getConstrainRectangleVec(
    path, padded_interpolated_points, num_fixed_points, farthest_idx, straight_line_idx);
  if (!rectangles) {
    return boost::none;
  }

  const auto traj_points =
    calculateTrajectory(padded_interpolated_points, rectangles.get(), farthest_idx, debug_data);
  // 如果没有计算出轨迹点，则返回boost::none
  if (!traj_points) {
    return boost::none;
  }

  debug_data.msg_stream << "        " << __func__ << ":= " << stop_watch_.toc(__func__)
                        << " [ms]\n";
  return *traj_points;
}





// 1219 why add eb for freespace planning
// 端到端Freespace轨迹输出 Trajectory ---> TrajectoryPoint
AC_ROS::autoware_auto_planning_msgs::msg::Trajectory EBPathOptimizer::getOptimizedTrajectoryForFreeSpace(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & freespaceTrajectory)
{
  [[maybe_unused]] int num_sampling_points_for_eb = 50;
  std::vector<AC_ROS::geometry_msgs::msg::Point> padded_interpolated_points;
  for (size_t i = 0; i < freespaceTrajectory.points.size(); ++i) {
    AC_ROS::geometry_msgs::msg::Point point;
    point = freespaceTrajectory.points[i].pose.position;
    padded_interpolated_points.push_back(point);
  }
  AC_ROS::autoware_auto_planning_msgs::msg::Trajectory emptyTrajectory;
  // std::cout<< padded_interpolated_points.size() <<"<padded_interpolated_points.size()"<<std::endl;
  // std::cout<< freespaceTrajectory.points.size() <<"<freespaceTrajectory.points.size()"<<std::endl;



  // const int farthest_idx = std::min(
  //   num_sampling_points_for_eb - 1, static_cast<int>(padded_interpolated_points.size() - 1));
  // 获取约束矩形向量，以 0，0.1，0.05 生成矩形，用于计算QP的约束条件，对应就是点能影响多少
  // std::cout << "======================= getConstrainRectangleVecForFreeSpace =======================" <<std::endl;
  const auto rectangles = getConstrainRectangleVecForFreeSpace(freespaceTrajectory);
  if (!rectangles) {
    std::cout<<"@@ EB Path Optimizer For Free Space: getConstrainRectangleVecForFreeSpace failed @@@"<<std::endl;
    return emptyTrajectory;
  }

  // 判断是否是反向的倒车轨迹
  bool is_reverse = false;
  for (size_t i = 0; i < freespaceTrajectory.points.size(); i++) {
    if(freespaceTrajectory.points.at(i).longitudinal_velocity_mps < 0){
      is_reverse = true;
      break;
    }
  }

  auto traj_points =
    calculateTrajectoryForFreeSpace(padded_interpolated_points, rectangles.get(), is_reverse);
  // 如果没有计算出轨迹点，则返回boost::none
  if (!traj_points) {
    std::cout<<"@@ EB Path Optimizer For Free Space: calculateTrajectoryForFreeSpace failed @@@"<<std::endl;
    return emptyTrajectory;
  }


  // add longitudinal_velocity_mps info in there
  for (size_t i = 0; i < freespaceTrajectory.points.size(); i++) {
    (*traj_points)[i].longitudinal_velocity_mps = freespaceTrajectory.points.at(i).longitudinal_velocity_mps;
  }

  AC_ROS::autoware_auto_planning_msgs::msg::Trajectory partial_trajectory;

  // partial_trajectory.header = freespaceTrajectory.header;
  partial_trajectory = freespaceTrajectory;

  for(size_t i = 0; i < freespaceTrajectory.points.size(); i++){
    partial_trajectory.points[i] = (*traj_points)[i];
  }

  // std::cout<<partial_trajectory.points[0].pose.position.x <<"<partial_trajectory.points[0].pose.position.xx"<<std::endl;
  // std::cout<<partial_trajectory.points[0].pose.position.y <<"<partial_trajectory.points[0].pose.position.yy"<<std::endl;
  return partial_trajectory;

}



// 传入farthest_idx debug_data
boost::optional<std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>>
EBPathOptimizer::calculateTrajectoryForFreeSpace(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & padded_interpolated_points,
  const std::vector<ConstrainRectangle> & constrain_rectangles, bool is_reverse)
{
  // update constrain for QP based on constrain rectangles
  // 根据约束矩形更新QP的约束条件
  // updateConstrain 里的参数 eb_param_.num_sampling_points_for_eb 需要改为完整轨迹长度
  updateConstrainForFreeSpace(padded_interpolated_points, constrain_rectangles);

  // solve QP and get optimized trajectory
  // 求解QP问题并获取优化后的轨迹点
  // const auto result = solveQP();
  const auto result = freespaceSolveQP();
  const auto optimized_points = result.first;
  const auto status = result.second;
  // 如果QP求解状态不是1（表示成功），则记录错误并返回boost::none
  if (status != 1) {
    std::cout << "@@ EB Path Optimizer For Free Space: OP status is not 1 @@@" << std::endl;
    return boost::none;
  }
  // std::cout<<"  result  @@@  optimized_points.size() "<<optimized_points.size()<<std::endl;
  // std::cout<<"  result  @@@  padded_interpolated_points.size() "<<padded_interpolated_points.size()<<std::endl;
  // for (size_t i = 0; i < padded_interpolated_points.size()-1 ; ++i) {
  //   autoware_auto_planning_msgs::msg::TrajectoryPoint tmp_point;
  //   auto x = optimized_points[i];
  //   auto y = optimized_points[i + padded_interpolated_points.size()];
  //   // std::cout<<"i :"<<i<<" x:"<<x<<" y:"<<y;
  // }
  // std::cout<<" "<<std::endl;
  // 需要动态变量传递 = convertOptimizedPointsToTrajectory 里的参数 eb_param_.num_sampling_points_for_eb 需要动态变量传递
  const auto traj_points =
    convertOptimizedPointsToTrajectoryForFreeSpace(optimized_points, constrain_rectangles, padded_interpolated_points.size(), is_reverse);
  return traj_points;
}



// QP求解轨迹
boost::optional<std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>>
EBPathOptimizer::calculateTrajectory(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & padded_interpolated_points,
  const std::vector<ConstrainRectangle> & constrain_rectangles, const int farthest_idx,
  DebugData & debug_data)
{
  stop_watch_.tic(__func__);

  // update constrain for QP based on constrain rectangles
  // 根据约束矩形更新QP的约束条件
  updateConstrain(padded_interpolated_points, constrain_rectangles);

  // solve QP and get optimized trajectory
  // 求解QP问题并获取优化后的轨迹点
  const auto result = solveQP();
  const auto optimized_points = result.first;
  const auto status = result.second;
  // 如果QP求解状态不是1（表示成功），则记录错误并返回boost::none
  if (status != 1) {
    utils::logOSQPSolutionStatus(status, "EB: ");
    return boost::none;
  }
  std::cout<<"@@@@  lane eb result  @@@@"<<std::endl;
  for (size_t i = 0; i < padded_interpolated_points.size() ; ++i) {
      AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint tmp_point;
      auto x = optimized_points[i];
      auto y = optimized_points[i + padded_interpolated_points.size()];
      std::cout<<"i :"<<i<<" x:"<<x<<" y:"<<y;
  }
  // 优化后的轨迹点转换为轨迹
  const auto traj_points =
    convertOptimizedPointsToTrajectory(optimized_points, constrain_rectangles, farthest_idx);

  debug_data.msg_stream << "          " << __func__ << ":= " << stop_watch_.toc(__func__)
                        << " [ms]\n";
  return traj_points;
}

// freespaceSolveQP
std::pair<std::vector<double>, int64_t> EBPathOptimizer::freespaceSolveQP()
{
  
    freespace_osqp_solver_ptr_->updateEpsRel(1.0e-10);
    freespace_osqp_solver_ptr_->updateEpsAbs(1.0e-8);

    const auto result = freespace_osqp_solver_ptr_->optimize();
    const auto optimized_points = std::get<0>(result);
    const auto status = std::get<3>(result);

    // utils::logOSQPSolutionStatus(std::get<3>(result), "EB: ");

    return std::make_pair(optimized_points, status);
}





std::pair<std::vector<double>, int64_t> EBPathOptimizer::solveQP()
{
  osqp_solver_ptr_->updateEpsRel(qp_param_.eps_rel);
  osqp_solver_ptr_->updateEpsAbs(qp_param_.eps_abs);

  const auto result = osqp_solver_ptr_->optimize();
  const auto optimized_points = std::get<0>(result);
  const auto status = std::get<3>(result);

  utils::logOSQPSolutionStatus(std::get<3>(result), "EB: ");

  return std::make_pair(optimized_points, status);
}

std::vector<AC_ROS::geometry_msgs::msg::Pose> EBPathOptimizer::getFixedPoints(
  const AC_ROS::geometry_msgs::msg::Pose & ego_pose,
  [[maybe_unused]] const std::vector<AC_ROS::autoware_auto_planning_msgs::msg::PathPoint> & path_points,
  const std::unique_ptr<Trajectories> & prev_trajs)
{
  /* use of prev_traj_points(fine resolution) instead of prev_opt_traj(coarse resolution)
     stabilize trajectory's yaw*/
  if (prev_trajs) {
    if (prev_trajs->smoothed_trajectory.empty()) {
      std::vector<AC_ROS::geometry_msgs::msg::Pose> empty_points;
      return empty_points;
    }
    const size_t begin_idx = motion_utils::findFirstNearestIndexWithSoftConstraints(
      prev_trajs->smoothed_trajectory, ego_pose, traj_param_.ego_nearest_dist_threshold,
      traj_param_.ego_nearest_yaw_threshold);
    const int backward_fixing_idx = std::max(
      static_cast<int>(
        begin_idx -
        traj_param_.backward_fixing_distance / traj_param_.delta_arc_length_for_trajectory),
      0);

    // NOTE: Fixed length of EB has to be longer than that of MPT.
    constexpr double forward_fixed_length_margin = 5.0;
    const double forward_fixed_length = std::max(
      current_ego_vel_ * traj_param_.forward_fixing_min_time + forward_fixed_length_margin,
      traj_param_.forward_fixing_min_distance);

    const int forward_fixing_idx = std::min(
      static_cast<int>(
        begin_idx + forward_fixed_length / traj_param_.delta_arc_length_for_trajectory),
      static_cast<int>(prev_trajs->smoothed_trajectory.size() - 1));
    std::vector<AC_ROS::geometry_msgs::msg::Pose> fixed_points;
    for (int i = backward_fixing_idx; i <= forward_fixing_idx; i++) {
      fixed_points.push_back(prev_trajs->smoothed_trajectory.at(i).pose);
    }
    return fixed_points;
  } else {
    std::vector<AC_ROS::geometry_msgs::msg::Pose> empty_points;
    return empty_points;
  }
}

EBPathOptimizer::CandidatePoints EBPathOptimizer::getCandidatePoints(
  const AC_ROS::geometry_msgs::msg::Pose & ego_pose,
  const std::vector<AC_ROS::autoware_auto_planning_msgs::msg::PathPoint> & path_points,
  const std::unique_ptr<Trajectories> & prev_trajs, DebugData & debug_data)
{
  const std::vector<AC_ROS::geometry_msgs::msg::Pose> fixed_points =
    getFixedPoints(ego_pose, path_points, prev_trajs);
  if (fixed_points.empty()) {
    CandidatePoints candidate_points = getDefaultCandidatePoints(path_points);
    return candidate_points;
  }

  // try to find non-fix points
  const auto opt_begin_idx = motion_utils::findNearestIndex(
    path_points, fixed_points.back(), std::numeric_limits<double>::max(),
    traj_param_.delta_yaw_threshold_for_closest_point);
  if (!opt_begin_idx) {
    CandidatePoints candidate_points;
    candidate_points.fixed_points = fixed_points;
    candidate_points.begin_path_idx = path_points.size();
    candidate_points.end_path_idx = path_points.size();
    return candidate_points;
  }

  const int begin_idx = std::min(
    static_cast<int>(opt_begin_idx.get()) + eb_param_.num_offset_for_begin_idx,
    static_cast<int>(path_points.size()) - 1);

  std::vector<AC_ROS::geometry_msgs::msg::Pose> non_fixed_points;
  for (size_t i = begin_idx; i < path_points.size(); i++) {
    non_fixed_points.push_back(path_points[i].pose);
  }
  CandidatePoints candidate_points;
  candidate_points.fixed_points = fixed_points;
  candidate_points.non_fixed_points = non_fixed_points;
  candidate_points.begin_path_idx = begin_idx;
  candidate_points.end_path_idx = path_points.size() - 1;

  debug_data.fixed_points = candidate_points.fixed_points;
  debug_data.non_fixed_points = candidate_points.non_fixed_points;
  return candidate_points;
}

// 处理插值点向量，使其长度与预期的采样点数量一致。
// 如果原始插值点的数量小于所需的采样点数量，则会通过复制制最后点的坐标来填补未达到的采样点位置。
// farthest_point_idx 表示已知的索引
std::vector<AC_ROS::geometry_msgs::msg::Point> EBPathOptimizer::getPaddedInterpolatedPoints(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points, const int farthest_point_idx)
{
  // 初始化补充插值点向量
  std::vector<AC_ROS::geometry_msgs::msg::Point> padded_interpolated_points;
  for (int i = 0; i < eb_param_.num_sampling_points_for_eb; i++) {
    if (i > farthest_point_idx) {
      // 如果索引i超过了最远点索引，则复制最远点的坐标
      padded_interpolated_points.push_back(interpolated_points[farthest_point_idx]);
    } else {
      padded_interpolated_points.push_back(interpolated_points[i]);
    }
  }
  return padded_interpolated_points;
}

EBPathOptimizer::CandidatePoints EBPathOptimizer::getDefaultCandidatePoints(
  const std::vector<AC_ROS::autoware_auto_planning_msgs::msg::PathPoint> & path_points)
{
  double accum_arc_length = 0;
  int end_path_idx = 0;
  std::vector<AC_ROS::geometry_msgs::msg::Pose> fixed_points;
  for (size_t i = 0; i < path_points.size(); i++) {
    if (i > 0) {
      accum_arc_length += tier4_autoware_utils::calcDistance2d(
        path_points[i].pose.position, path_points[i - 1].pose.position);
    }
    if (
      accum_arc_length > eb_param_.num_sampling_points_for_eb * eb_param_.delta_arc_length_for_eb) {
      break;
    }
    end_path_idx = i;
    fixed_points.push_back(path_points[i].pose);
  }
  CandidatePoints candidate_points;
  candidate_points.fixed_points = fixed_points;
  candidate_points.begin_path_idx = 0;
  candidate_points.end_path_idx = end_path_idx;
  return candidate_points;
}

int EBPathOptimizer::getNumFixedPoints(
  const std::vector<AC_ROS::geometry_msgs::msg::Pose> & fixed_points,
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points, const int farthest_idx)
{
  int num_fixed_points = 0;
  if (!fixed_points.empty() && !interpolated_points.empty()) {
    std::vector<AC_ROS::geometry_msgs::msg::Point> interpolated_points =
      interpolation_utils::getInterpolatedPoints(fixed_points, eb_param_.delta_arc_length_for_eb);
    num_fixed_points = interpolated_points.size();
  }
  num_fixed_points = std::min(num_fixed_points, farthest_idx);
  return num_fixed_points;
}

std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>
EBPathOptimizer::convertOptimizedPointsToTrajectory(
  const std::vector<double> optimized_points,
  [[maybe_unused]] const std::vector<ConstrainRectangle> & constraints, const int farthest_idx)
{
  std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint> traj_points;
  for (int i = 0; i <= farthest_idx; i++) {
    AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint tmp_point;
    tmp_point.pose.position.x = optimized_points[i];
    tmp_point.pose.position.y = optimized_points[i + eb_param_.num_sampling_points_for_eb];
    traj_points.push_back(tmp_point);
  }
  for (size_t i = 0; i < traj_points.size(); i++) {
    if (i > 0) {
      traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
        traj_points[i].pose.position, traj_points[i - 1].pose.position);
    } else if (i == 0 && traj_points.size() > 1) {
      traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
        traj_points[i + 1].pose.position, traj_points[i].pose.position);
    }
  }
  return traj_points;
}

// 在原始函数基础上，增加了对 free_space 的支持，将eb_param_.num_sampling_points_for_eb移动为完整轨迹边点的数量
std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>
EBPathOptimizer::convertOptimizedPointsToTrajectoryForFreeSpace(
  const std::vector<double> optimized_points,
  [[maybe_unused]] const std::vector<ConstrainRectangle> & constraints, const int farthest_idx,bool is_reverse)
{

  std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint> traj_points;
  for (int i = 0; i <= farthest_idx; i++) {
    AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint tmp_point;
    tmp_point.pose.position.x = optimized_points[i];
    tmp_point.pose.position.y = optimized_points[i + farthest_idx];
    traj_points.push_back(tmp_point);
  }
  // 原版代码
  // for (size_t i = 0; i < traj_points.size(); i++) {
  //   if (i > 0) {
  //     traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
  //       traj_points[i].pose.position, traj_points[i - 1].pose.position);
  //   } else if (i == 0 && traj_points.size() > 1) {
  //     traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
  //       traj_points[i + 1].pose.position, traj_points[i].pose.position);
  //   }
  // }

  for (size_t i = 0; i < traj_points.size(); i++) {
    if (i > 0) {
      if( is_reverse)
      {
        traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
          traj_points[i -1].pose.position, traj_points[i].pose.position);
      }else{
        traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
          traj_points[i].pose.position, traj_points[i - 1].pose.position);
      }


    
    } else if (i == 0 && traj_points.size() > 1) {
      if(is_reverse){
        traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
          traj_points[i].pose.position, traj_points[i +1].pose.position);
      }else{
        traj_points[i].pose.orientation = geometry_utils::getQuaternionFromPoints(
          traj_points[i + 1].pose.position, traj_points[i].pose.position);
      }

    }
  }

  return traj_points;
}


// 修改getConstrainRectangleVec 改成，获取支持 free_spac
boost::optional<std::vector<ConstrainRectangle>> EBPathOptimizer::getConstrainRectangleVecForFreeSpace(
  const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & trajectory)
{

  // 计算插值点的信息
  auto curvatures = points_utils::calcCurvature(trajectory.points, 10);

  // 初始化约束矩形向量，大小为采样点的数量
  std::vector<ConstrainRectangle> smooth_constrain_rects(trajectory.points.size());
  for (size_t i = 0; i < trajectory.points.size(); i++) {
    Anchor anchor;
    anchor.pose.position = trajectory.points[i].pose.position;
    anchor.pose.orientation = trajectory.points[i].pose.orientation;



  // TODO @why add more choice for clearance
  /*
  // four types of rectangle for various types
  // 根据不同的情况使用不同类型的矩形
  if (i == 0 || i == 1 || i == farthest_point_idx - 1 || i < num_fixed_points - 1) {
    // rect has four points for a rectangle in map coordinate
    // 对于起始点，第二个点，最远点之前的点和固定点之前的点，使用固定清除矩形 clearance_for_fixing = 0 ...
    const auto rect = getConstrainRectangle(anchor, eb_param_.clearance_for_fixing);
    smooth_constrain_rects[i] = rect;
  } else if ( // NOLINT
    num_joint_buffer_points = 3
    i >= num_fixed_points - eb_param_.num_joint_buffer_points &&
    i <= num_fixed_points + eb_param_.num_joint_buffer_points) {
    // 对于固定点附近的点，使用关节清除矩形 clearance_for_joint = 0.1
    const auto rect = getConstrainRectangle(anchor, eb_param_.clearance_for_joint);
    smooth_constrain_rects[i] = rect;
  } else if (i >= straight_idx) {
    // 对于直线之后的点，使用直线清除矩形 clearance_for_straight_line = 0.05
    const auto rect = getConstrainRectangle(anchor, eb_param_.clearance_for_straight_line);
    smooth_constrain_rects[i] = rect;
  } else {
    // 对于其他点，根据曲率和仅平滑清除参数生成矩形 clearance_for_only_smoothing = 0.1 这个矩形的作用是？
    const double min_x = -eb_param_.clearance_for_only_smoothing;
    const double max_x = eb_param_.clearance_for_only_smoothing;
    const double min_y = curvatures[i] > 0 ? 0 : -eb_param_.clearance_for_only_smoothing;
    const double max_y = curvatures[i] <= 0 ? 0 : eb_param_.clearance_for_only_smoothing;
    const auto rect = getConstrainRectangle(anchor, min_x, max_x, min_y, max_y);
    smooth_constrain_rects[i] = rect;
  }
  */
  // 根据不同的情况生成不同类型的矩形
  size_t farthest_point_idx = trajectory.points.size();
  size_t num_fixed_points = 3;
  if (i == 0 || i == 1 || i == farthest_point_idx - 1 || i < num_fixed_points - 1) {
    // rect has four points for a rectangle in map coordinate
    // 对于起始点，第二个点，最远点之前的点和固定点之前的点，使用固定清除矩形 clearance_for_fixing = 0 ...
    const auto rect = getConstrainRectangle(anchor, 0.0);
    smooth_constrain_rects[i] = rect;
  } else if ( // NOLINT
    // num_joint_buffer_points = 3
    i >= num_fixed_points - 1 &&
    i < num_fixed_points + 1) {
    // 对于连接处的点，使用连接点的约束矩形 clearance_for_joint = 0.1
    const auto rect = getConstrainRectangle(anchor, 0.5);
    smooth_constrain_rects[i] = rect;
  } else {
    // 对于其他点，根据曲率和仅平滑清除参数生成矩形 clearance_for_only_smoothing = 0.1 这个矩形的作用是？
    double clearance_for_only_smoothing = 0.5;
    const double min_x = -clearance_for_only_smoothing;
    const double max_x = clearance_for_only_smoothing;
    const double min_y = curvatures[i] > 0 ? 0 : -clearance_for_only_smoothing;
    const double max_y = curvatures[i] <= 0 ? 0 : clearance_for_only_smoothing;
    const auto rect = getConstrainRectangle(anchor, min_x, max_x, min_y, max_y);
    smooth_constrain_rects[i] = rect;
  }



  // std::cout<<"i= "<<i <<std::endl;
  // std::cout<<"anchor.pose.position.x = "<<anchor.pose.position.x<<std::endl;
  // std::cout<<"anchor.pose.position.y = "<<anchor.pose.position.y<<std::endl;
  // std::cout<<"rect.top_left.x = "<<rect.top_left.x<<std::endl;
  // std::cout<<"rect.top_left.y = "<<rect.top_left.y<<std::endl;
  // std::cout<<"rect.top_right.x = "<<rect.top_right.x<<std::endl;
  // std::cout<<"rect.top_right.y = "<<rect.top_right.y<<std::endl;
  // std::cout<<"rect.bottom_left.x = "<<rect.bottom_left.x<<std::endl;
  // std::cout<<"rect.bottom_left.y = "<<rect.bottom_left.y<<std::endl;
  // std::cout<<"rect.bottom_right.x = "<<rect.bottom_right.x<<std::endl;
  // std::cout<<"rect.bottom_right.y = "<<rect.bottom_right.y<<std::endl;
  // std::cout<<std::endl;

  // std::cout<<"rect2.top_left.x = "<<rect2.top_left.x<<std::endl;
  // std::cout<<"rect2.top_left.y = "<<rect2.top_left.y<<std::endl;
  // std::cout<<"rect2.top_right.x = "<<rect2.top_right.x<<std::endl;
  // std::cout<<"rect2.top_right.y = "<<rect2.top_right.y<<std::endl;
  // std::cout<<"rect2.bottom_left.x = "<<rect2.bottom_left.x<<std::endl;
  // std::cout<<"rect2.bottom_left.y = "<<rect2.bottom_left.y<<std::endl;
  // std::cout<<"rect2.bottom_right.x = "<<rect2.bottom_right.x<<std::endl;
  // std::cout<<"rect2.bottom_right.y = "<<rect2.bottom_right.y<<std::endl;
  
  }
  // 返回生成的约束矩形向量
  return smooth_constrain_rects;
}




boost::optional<std::vector<ConstrainRectangle>> EBPathOptimizer::getConstrainRectangleVec(
  const AC_ROS::autoware_auto_planning_msgs::msg::Path & path,
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points, const int num_fixed_points,
  const int farthest_point_idx, const int straight_idx)
{
  // 计算插值点的曲率
  auto curvatures = points_utils::calcCurvature(interpolated_points, 10);
  
  // 初始化约束矩形向量，大小为采样点的数量
  std::vector<ConstrainRectangle> smooth_constrain_rects(eb_param_.num_sampling_points_for_eb);
  for (int i = 0; i < eb_param_.num_sampling_points_for_eb; i++) {
    // `Anchor` has pose + velocity
    // 获取锚点，包含位置和速度，在interpolated_points的i点找对应到path中的点
    const Anchor anchor = getAnchor(interpolated_points, i, path.points);

    // four types of rectangle for various types
    // 根据不同的情况生成不同类型的矩形
    if (i == 0 || i == 1 || i >= farthest_point_idx - 1 || i < num_fixed_points - 1) {
      std::cout<<"i:"<<i<<" clearance_for_fixing "<<eb_param_.clearance_for_fixing<<std::endl;
      // rect has four points for a rectangle in map coordinate
      // 对于起始点，第二个点，最远点之前的点和固定点之前的点，使用固定清除矩形 clearance_for_fixing = 0 ...
      const auto rect = getConstrainRectangle(anchor, eb_param_.clearance_for_fixing);
      smooth_constrain_rects[i] = rect;
    } else if (  // NOLINT
      // num_joint_buffer_points = 3
      i >= num_fixed_points - eb_param_.num_joint_buffer_points &&
      i <= num_fixed_points + eb_param_.num_joint_buffer_points) {
      // 对于固定点附近的点，使用关节清楚矩形 clearance_for_joint = 0.1
      std::cout<<"i:"<<i<<" clearance_for_joint "<<eb_param_.clearance_for_joint<<std::endl;

      const auto rect = getConstrainRectangle(anchor, eb_param_.clearance_for_joint);
      smooth_constrain_rects[i] = rect;
    } else if (i >= straight_idx) {
      // 对于直线起始点之后的点，使用直线的约束矩形 clearance_for_straight_line = 0.05
      std::cout<<"i:"<<i<<" clearance_for_straight_line "<<eb_param_.clearance_for_straight_line<<std::endl;
      const auto rect = getConstrainRectangle(anchor, eb_param_.clearance_for_straight_line);
      smooth_constrain_rects[i] = rect;
    } else {
      // 对于其他点，根据曲率和仅平滑清除参数生成矩形 clearance_for_only_smoothing = 0.1 这个矩形的作用是？
      std::cout<<"i:"<<i<<" clearance_for_only_smoothing "<<eb_param_.clearance_for_only_smoothing<<std::endl;

      const double min_x = -eb_param_.clearance_for_only_smoothing;
      const double max_x = eb_param_.clearance_for_only_smoothing;
      const double min_y = curvatures[i] > 0 ? 0 : -eb_param_.clearance_for_only_smoothing;
      const double max_y = curvatures[i] <= 0 ? 0 : eb_param_.clearance_for_only_smoothing;
      const auto rect = getConstrainRectangle(anchor, min_x, max_x, min_y, max_y);
      smooth_constrain_rects[i] = rect;
    }
    // std::cout<<"i: "<<i<<std::endl;
    // std::cout<<"rect.top_left.x = "<<smooth_constrain_rects[i].top_left.x<<std::endl;
    // std::cout<<"rect.top_left.y = "<<smooth_constrain_rects[i].top_left.y<<std::endl;
    // std::cout<<"rect.top_right.x = "<<smooth_constrain_rects[i].top_right.x<<std::endl;
    // std::cout<<"rect.top_right.y = "<<smooth_constrain_rects[i].top_right.y<<std::endl;
    // std::cout<<"rect.bottom_left.x = "<<smooth_constrain_rects[i].bottom_left.x<<std::endl;
    // std::cout<<"rect.bottom_left.y = "<<smooth_constrain_rects[i].bottom_left.y<<std::endl;
    // std::cout<<"rect.bottom_right.x = "<<smooth_constrain_rects[i].bottom_right.x<<std::endl;
    // std::cout<<"rect.bottom_right.y = "<<smooth_constrain_rects[i].bottom_right.y<<std::endl;

  }
  // 返回生成的约束矩形向量
  return smooth_constrain_rects;
}






//  修改 num_points 为完整轨迹点的数量
void EBPathOptimizer::updateConstrainForFreeSpace(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points,
  const std::vector<ConstrainRectangle> & rectangle_points)
{
  const int num_points = interpolated_points.size();
  // std::cout<<"updateConstrainForFreeSpace num_points = "<<num_points<<std::endl;
  Eigen::MatrixXd A = default_a_matrix_;
  std::vector<double> lower_bound(num_points * 2, 0.0);
  std::vector<double> upper_bound(num_points * 2, 0.0);
  for (int i = 0; i < num_points; ++i) {
    // std::cout<<"==== i : "<<i<<"===="<<std::endl;
    // std::cout<<"interpolated_points[i].x = "<<interpolated_points[i].x<<std::endl;
    // std::cout<<"interpolated_points[i].y = "<<interpolated_points[i].y<<std::endl;
    // std::cout<<"rectangle_points[i].top_left.x = "<<rectangle_points[i].top_left.x<<std::endl;
    // std::cout<<"rectangle_points[i].top_left.y = "<<rectangle_points[i].top_left.y<<std::endl;
    // std::cout<<"rectangle_points[i].top_right.x = "<<rectangle_points[i].top_right.x<<std::endl;
    // std::cout<<"rectangle_points[i].top_right.y = "<<rectangle_points[i].top_right.y<<std::endl;
    // std::cout<<"rectangle_points[i].bottom_left.x = "<<rectangle_points[i].bottom_left.x<<std::endl;
    // std::cout<<"rectangle_points[i].bottom_left.y = "<<rectangle_points[i].bottom_left.y<<std::endl;
    // std::cout<<"rectangle_points[i].bottom_right.x = "<<rectangle_points[i].bottom_right.x<<std::endl;
    // std::cout<<"rectangle_points[i].bottom_right.y = "<<rectangle_points[i].bottom_right.y<<std::endl;
    // std::cout<<std::endl;
    Constrain constrain =
      getConstrainFromConstrainRectangle(interpolated_points[i], rectangle_points[i]);
    A(i, i) = constrain.top_and_bottom.x_coef;
    A(i, i + num_points) = constrain.top_and_bottom.y_coef;
    A(i + num_points, i) = constrain.left_and_right.x_coef;
    A(i + num_points, i + num_points) = constrain.left_and_right.y_coef;
    lower_bound[i] = constrain.top_and_bottom.lower_bound;
    upper_bound[i] = constrain.top_and_bottom.upper_bound;
    lower_bound[i + num_points] = constrain.left_and_right.lower_bound;
    upper_bound[i + num_points] = constrain.left_and_right.upper_bound;


    // std::cout<<"===================================================="<<std::endl;
  }
  // std::cout<< "Matrix A:" << std::endl;
  // for (int i = 0; i < A.rows(); ++i) {
  //   for (int j = 0; j < A.cols(); ++j) {
  //     std::cout << A(i, j) << \" \";
  //   }
  //   std::cout << std::endl;
  // }
  // std::cout << std::endl;
  // std::cout << "Lower Bound:" << std::endl;
  // for (size_t i = 0; i < lower_bound.size(); ++i) {
  //   std::cout << lower_bound[i] << " ";
  // }
  // std::cout << std::endl;
  // std::cout << "Upper Bound:" << std::endl;
  // for (size_t i = 0; i < upper_bound.size(); ++i) {
  //   std::cout << upper_bound[i] << " ";
  // }
  // std::cout << std::endl;
  freespace_osqp_solver_ptr_->updateBounds(lower_bound, upper_bound);
  freespace_osqp_solver_ptr_->updateA(A);
}


void EBPathOptimizer::updateConstrain(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points,
  const std::vector<ConstrainRectangle> & rectangle_points)
{
  const int num_points = eb_param_.num_sampling_points_for_eb;

  Eigen::MatrixXd A = default_a_matrix_;
  std::vector<double> lower_bound(num_points * 2, 0.0);
  std::vector<double> upper_bound(num_points * 2, 0.0);
  for (int i = 0; i < num_points; ++i) {
    // std::cout<<"==== i : "<<i<<"===="<<std::endl;
  // std::cout<<"interpolated_points[i].x = "<<interpolated_points[i].x<<std::endl;
  // std::cout<<"interpolated_points[i].y = "<<interpolated_points[i].y<<std::endl;
  // std::cout<<"rectangle_points[i].top_left.x = "<<rectangle_points[i].top_left.x<<std::endl;
  // std::cout<<"rectangle_points[i].top_left.y = "<<rectangle_points[i].top_left.y<<std::endl;
  // std::cout<<"rectangle_points[i].top_right.x = "<<rectangle_points[i].top_right.x<<std::endl;
  // std::cout<<"rectangle_points[i].top_right.y = "<<rectangle_points[i].top_right.y<<std::endl;
  // std::cout<<"rectangle_points[i].bottom_left.x = "<<rectangle_points[i].bottom_left.x<<std::endl;
  // std::cout<<"rectangle_points[i].bottom_left.y = "<<rectangle_points[i].bottom_left.y<<std::endl;
  // std::cout<<"rectangle_points[i].bottom_right.x = "<<rectangle_points[i].bottom_right.x<<std::endl;
  // std::cout<<"rectangle_points[i].bottom_right.y = "<<rectangle_points[i].bottom_right.y<<std::endl;
    Constrain constrain =
      getConstrainFromConstrainRectangle(interpolated_points[i], rectangle_points[i]);
    A(i, i) = constrain.top_and_bottom.x_coef;
    A(i, i + num_points) = constrain.top_and_bottom.y_coef;
    A(i + num_points, i) = constrain.left_and_right.x_coef;
    A(i + num_points, i + num_points) = constrain.left_and_right.y_coef;
    lower_bound[i] = constrain.top_and_bottom.lower_bound;
    upper_bound[i] = constrain.top_and_bottom.upper_bound;
    lower_bound[i + num_points] = constrain.left_and_right.lower_bound;
    upper_bound[i + num_points] = constrain.left_and_right.upper_bound;
  }
  
  // std::cout << "Matrix A:" << std::endl;
  // for (int i = 0; i < A.rows(); ++i) {
  //   for (int j = 0; j < A.cols(); ++j) {
  //     std::cout << A(i, j) << " ";
  //   }
  //   std::cout << std::endl;
  // }
  // std::cout << "Lower Bound: size "<<lower_bound.size()<<" ";
  // for (size_t i = 0; i < lower_bound.size(); ++i) {
  //   std::cout << lower_bound[i] << " ";
  // }
  // std::cout << std::endl;
  // std::cout << "Upper Bound: size "<<upper_bound.size()<<" ";
  // for (size_t i = 0; i < upper_bound.size(); ++i) {
  //   std::cout << upper_bound[i] << " ";
  // }
  // std::cout << std::endl;
  osqp_solver_ptr_->updateBounds(lower_bound, upper_bound);
  osqp_solver_ptr_->updateA(A);
}

// 获取一个包含位置和方向的锚点
EBPathOptimizer::Anchor EBPathOptimizer::getAnchor(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points, const int interpolated_idx,
  const std::vector<AC_ROS::autoware_auto_planning_msgs::msg::PathPoint> & path_points) const
{
  AC_ROS::geometry_msgs::msg::Pose pose;
  pose.position = interpolated_points[interpolated_idx];
  if (interpolated_idx > 0) {
    pose.orientation = geometry_utils::getQuaternionFromPoints(
      interpolated_points[interpolated_idx], interpolated_points[interpolated_idx - 1]);
  } else if (interpolated_idx == 0 && interpolated_points.size() > 1) {
    // 如果当前插值点索引为0且至少有两个插值点，计算第一个点和第二个点之间的方向
    pose.orientation = geometry_utils::getQuaternionFromPoints(
      interpolated_points[interpolated_idx + 1], interpolated_points[interpolated_idx]);
  }
  // 在路径点中找到与当前姿态最近的点的索引
  const auto opt_nearest_idx = motion_utils::findNearestIndex(
    path_points, pose, std::numeric_limits<double>::max(),
    traj_param_.delta_yaw_threshold_for_closest_point);
  // 如果找到了有效的缩影，使用该索引;否则使用0
  const int nearest_idx = opt_nearest_idx ? *opt_nearest_idx : 0;
  
  // 获取最近路径点的方向
  const AC_ROS::geometry_msgs::msg::Quaternion nearest_q = path_points[nearest_idx].pose.orientation;
  Anchor anchor;
  anchor.pose.position = interpolated_points[interpolated_idx];
  anchor.pose.orientation = nearest_q;
  return anchor;
}

int EBPathOptimizer::getStraightLineIdx(
  const std::vector<AC_ROS::geometry_msgs::msg::Point> & interpolated_points, const int farthest_point_idx,
  std::vector<AC_ROS::geometry_msgs::msg::Point> & debug_detected_straight_points)
{
  double prev_yaw = 0;
  int straight_line_idx = farthest_point_idx;
  for (int i = farthest_point_idx; i >= 0; i--) {
    if (i < farthest_point_idx) {
      const double yaw =
        tier4_autoware_utils::calcAzimuthAngle(interpolated_points[i], interpolated_points[i + 1]);
      const double delta_yaw = yaw - prev_yaw;
      const double norm_delta_yaw = tier4_autoware_utils::normalizeRadian(delta_yaw);
      if (std::fabs(norm_delta_yaw) > traj_param_.delta_yaw_threshold_for_straight) {
        break;
      }
      straight_line_idx = i;
      prev_yaw = yaw;
    } else if (i == farthest_point_idx && farthest_point_idx >= 1) {
      const double yaw =
        tier4_autoware_utils::calcAzimuthAngle(interpolated_points[i - 1], interpolated_points[i]);
      prev_yaw = yaw;
    }
  }
  for (int i = straight_line_idx; i <= farthest_point_idx; i++) {
    debug_detected_straight_points.push_back(interpolated_points[i]);
  }
  return straight_line_idx;
}

EBPathOptimizer::Constrain EBPathOptimizer::getConstrainFromConstrainRectangle(
  const AC_ROS::geometry_msgs::msg::Point & interpolated_point, const ConstrainRectangle & constrain_range)
{
  Constrain constrain;
  // 计算矩形顶部和左侧的边的差值
  const double top_dx = constrain_range.top_left.x - constrain_range.top_right.x;
  const double top_dy = constrain_range.top_left.y - constrain_range.top_right.y;
  const double left_dx = constrain_range.top_left.x - constrain_range.bottom_left.x;
  const double left_dy = constrain_range.top_left.y - constrain_range.bottom_left.y;
  // std::cout<<"getConstrainFromConstrainRectangle"<<std::endl;
  /*
  // 如果矩形的两条边非常接近于零（即矩形实际上是一条线段）
  if (
    std::fabs(top_dx) < epsilon_ && std::fabs(top_dy) < epsilon_ && std::fabs(left_dx) < epsilon_ &&
    std::fabs(left_dy) < epsilon_) {
    std::cout<<" CASE 1 "<<std::endl;
    // 设置顶部和底部的约束条件为点的x和y坐标之后
    constrain.top_and_bottom.x_coef = 1;
    constrain.top_and_bottom.y_coef = 1;
    constrain.top_and_bottom.lower_bound = interpolated_point.x + interpolated_point.y;
    constrain.top_and_bottom.upper_bound = interpolated_point.x + interpolated_point.y;
    // 设置左侧和右侧的约束条件为点的y坐标减去x坐标
    constrain.left_and_right.x_coef = -1;
    constrain.left_and_right.y_coef = 1;
    constrain.left_and_right.lower_bound = interpolated_point.y - interpolated_point.x;
    constrain.left_and_right.upper_bound = interpolated_point.y - interpolated_point.x;
  }

  else if (std::fabs(top_dx) < epsilon_) {
    std::cout<<" CASE 2 "<<std::endl;

    // 如果矩形的顶边非常接近于水平线
    constrain.top_and_bottom.x_coef = 1;
    constrain.top_and_bottom.y_coef = epsilon_;
    constrain.top_and_bottom.lower_bound = interpolated_point.x;
    constrain.top_and_bottom.upper_bound = interpolated_point.x;
    // 计算左侧和右侧的约束条件
    constrain.left_and_right =
      getConstrainLines(left_dx, left_dy, constrain_range.top_left, constrain_range.top_right);
  } else if (std::fabs(top_dy) < epsilon_) {
    std::cout<<" CASE 3 "<<std::endl;

    // 如果矩形的顶边非常接近于垂直线
    constrain.top_and_bottom.x_coef = epsilon_;
    constrain.top_and_bottom.y_coef = 1;
    constrain.top_and_bottom.lower_bound = interpolated_point.y;
    constrain.top_and_bottom.upper_bound = interpolated_point.y;
    // 计算左侧和右侧的约束条件
    constrain.left_and_right =
      getConstrainLines(left_dx, left_dy, constrain_range.top_left, constrain_range.top_right);
  } else if (std::fabs(left_dx) < epsilon_) {
    std::cout<<" CASE 4 "<<std::endl;

    // 如果矩形的左边非常接近于垂直线
    constrain.left_and_right.x_coef = 1;
    constrain.left_and_right.y_coef = epsilon_;
    constrain.left_and_right.lower_bound = interpolated_point.x;
    constrain.left_and_right.upper_bound = interpolated_point.x;
    // 计算顶部和底部的约束条件
    constrain.top_and_bottom =
      getConstrainLines(top_dx, top_dy, constrain_range.top_left, constrain_range.bottom_left);
  } else if (std::fabs(left_dy) < epsilon_) {
    std::cout<<" CASE 5 "<<std::endl;

    // 如果矩形的左边非常接近于水平线
    constrain.left_and_right.x_coef = epsilon_;
    constrain.left_and_right.y_coef = 1;
    constrain.left_and_right.lower_bound = interpolated_point.y;
    constrain.left_and_right.upper_bound = interpolated_point.y;
    // 计算顶部和底部的约束条件
    constrain.top_and_bottom =
      getConstrainLines(top_dx, top_dy, constrain_range.top_left, constrain_range.bottom_left);
  } else {
    std::cout<<" CASE 6 "<<std::endl;

    // 如果矩形不是特殊的线段或接近于水平/垂直线
    // 计算顶部和底部以及左侧和右侧的约束条件
    constrain.top_and_bottom =
      getConstrainLines(top_dx, top_dy, constrain_range.top_left, constrain_range.bottom_left);
    constrain.left_and_right =
      getConstrainLines(left_dx, left_dy, constrain_range.top_left, constrain_range.top_right);
  }
  */



 // =========================================================================================
 // 我觉得 逻辑可以优化一下，比如 矩形的两条边都非常接近于零，那就直接返回一个约束条件，不用再计算了
 // 计算顶部和底部的约束条件
  if (std::fabs(top_dx) < epsilon_) {
    // std::cout<<" CASE 2 "<<std::endl;
    // 如果矩形的顶边非常接近于水平线
    constrain.top_and_bottom.x_coef = 1;
    constrain.top_and_bottom.y_coef = epsilon_;
    constrain.top_and_bottom.lower_bound = interpolated_point.x;
    constrain.top_and_bottom.upper_bound = interpolated_point.x;
  } else if (std::fabs(top_dy) < epsilon_) {
    // std::cout<<" CASE 3 "<<std::endl;
    // 如果矩形的顶边非常接近于垂直线
    constrain.top_and_bottom.x_coef = epsilon_;
    constrain.top_and_bottom.y_coef = 1;
    constrain.top_and_bottom.lower_bound = interpolated_point.y;
    constrain.top_and_bottom.upper_bound = interpolated_point.y;
  }else{
    constrain.top_and_bottom =
      getConstrainLines(top_dx, top_dy, constrain_range.top_left, constrain_range.bottom_left);
  }

  // 计算左侧和右侧的约束条件
  if (std::fabs(left_dx) < epsilon_) {
    // std::cout<<" CASE 4 "<<std::endl;
    // 如果矩形的左边非常接近于垂直线
    constrain.left_and_right.x_coef = 1;
    constrain.left_and_right.y_coef = epsilon_;
    constrain.left_and_right.lower_bound = interpolated_point.x;
    constrain.left_and_right.upper_bound = interpolated_point.x;
  } else if (std::fabs(left_dy) < epsilon_) {
    // std::cout<<" CASE 5 "<<std::endl;
    // 如果矩形的左边非常接近于水平线
    constrain.left_and_right.x_coef = epsilon_;
    constrain.left_and_right.y_coef = 1;
    constrain.left_and_right.lower_bound = interpolated_point.y;
    constrain.left_and_right.upper_bound = interpolated_point.y;
  }else{
    constrain.left_and_right =
      getConstrainLines(left_dx, left_dy, constrain_range.top_left, constrain_range.top_right);
  }
  if (
    std::fabs(top_dx) < epsilon_ && std::fabs(top_dy) < epsilon_ && std::fabs(left_dx) < epsilon_ && 
    std::fabs(left_dy) < epsilon_) {
    // std::cout<<" CASE 1 "<<std::endl;
    // 设置顶部和底部的约束条件为点的x和y坐标之后
    constrain.top_and_bottom.x_coef = 1;
    constrain.top_and_bottom.y_coef = 1;
    constrain.top_and_bottom.lower_bound = interpolated_point.x + interpolated_point.y;
    constrain.top_and_bottom.upper_bound = interpolated_point.x + interpolated_point.y;
    // 设置左侧和右侧的约束条件为点的y坐标减去x坐标
    constrain.left_and_right.x_coef = -1;
    constrain.left_and_right.y_coef = 1;
    constrain.left_and_right.lower_bound = interpolated_point.y - interpolated_point.x;
    constrain.left_and_right.upper_bound = interpolated_point.y - interpolated_point.x;
  }




  // std::cout<<"interpolated_point.x = "<<interpolated_point.x<<std::endl;
  // std::cout<<"interpolated_point.y = "<<interpolated_point.y<<std::endl;
  // std::cout<<"constrain_range.top_left.x = "<<constrain_range.top_left.x<<std::endl;
  // std::cout<<"constrain_range.top_left.y = "<<constrain_range.top_left.y<<std::endl;
  // std::cout<<"constrain_range.top_right.x = "<<constrain_range.top_right.x<<std::endl;
  // std::cout<<"constrain_range.top_right.y = "<<constrain_range.top_right.y<<std::endl;
  // std::cout<<"constrain_range.bottom_left.x = "<<constrain_range.bottom_left.x<<std::endl;
  // std::cout<<"constrain_range.bottom_left.y = "<<constrain_range.bottom_left.y<<std::endl;
  // std::cout<<"constrain_range.bottom_right.x = "<<constrain_range.bottom_right.x<<std::endl;
  // std::cout<<"constrain_range.bottom_right.y = "<<constrain_range.bottom_right.y<<std::endl;
  // std::cout<<"top_dx = "<<top_dx<<std::endl;
  // std::cout<<"top_dy = "<<top_dy<<std::endl;
  // std::cout<<"left_dx = "<<left_dx<<std::endl;
  // std::cout<<"left_dy = "<<left_dy<<std::endl;
  // std::cout<<"A(i, i) = "<<constrain.top_and_bottom.x_coef<<std::endl;
  // std::cout<<"A(i, i + num_points) = "<<constrain.top_and_bottom.y_coef<<std::endl;
  // std::cout<<"A(i + num_points, i) = "<<constrain.left_and_right.x_coef<<std::endl;
  // std::cout<<"A(i + num_points, i + num_points) constrain.left_and_right.y_coef = "<<constrain.left_and_right.y_coef<<std::endl;
  // std::cout<<"lower_bound[i] constrain.top_and_bottom_lower_bound = "<<constrain.top_and_bottom.lower_bound<<std::endl;
  // std::cout<<"upper_bound[i] constrain.top_and_bottom_upper_bound = "<<constrain.top_and_bottom.upper_bound<<std::endl;
  // std::cout<<"lower_bound[i + num_points] constrain.left_and_right_lower_bound = "<<constrain.left_and_right.lower_bound<<std::endl;
  // std::cout<<"upper_bound[i + num_points] constrain.left_and_right_upper_bound = "<<constrain.left_and_right.upper_bound<<std::endl;
  return constrain;
}

// EBPathOptimizer类的成员函数，用于计算两条线之间的约束条件
// 确定两条线段之间的约束条件，这些条件可以用来限制路径规划中的路径，使其保持在两条线段之间，函数首先计算两条线段的斜率和截距，然后根据这些值确定约束线的方程和边界。
// 这个函数假设两条线段不平行（即dx不为0），如果线段平行，斜率将是无穷大，这种情况下需要特殊处理。
EBPathOptimizer::ConstrainLines EBPathOptimizer::getConstrainLines(
  const double dx, const double dy, const AC_ROS::geometry_msgs::msg::Point & point,
  const AC_ROS::geometry_msgs::msg::Point & opposite_point)
{
  // 创建一个ConstrainLines类型的实例，用于存储约束线的系数和边界值
  ConstrainLines constrain_point;

  // 计算两条线段的斜率（dy/dx), 这里假设dx不为0，因为如果dx为0，则表示线段垂直，斜率将是无穷大
  const double slope = dy / dx;
  // 计算第一条线段的y轴截距，使用与上面相同的方法
  // 截距计算公式为y = mx + b, 这里我们解出b
  const double intercept = point.y - slope * point.x;
  // 计算第二条线段的y轴截距，使用与上面相同的方法
  const double intercept2 = opposite_point.y - slope * opposite_point.x;
  // 设置约束线的x系数和y系数
  // 这里x系数是斜率的相反数，y系数是1，表示约束线方程为 y = -slope*x + b
  constrain_point.x_coef = -1 * slope;
  constrain_point.y_coef = 1;

  // 确定约束线的下界和上界
  // 如果第一条线段的截距大于第二条线段的截距，则下界是第二条线段的截距，上界是第一条线段的截距
  // 否则，下界是第一条线段的截距，上界是第二条线段的截距
  if (intercept > intercept2) {
    constrain_point.lower_bound = intercept2;
    constrain_point.upper_bound = intercept;
  } else {
    constrain_point.lower_bound = intercept;
    constrain_point.upper_bound = intercept2;
  }
  return constrain_point;
}

// 这个函数的主要目的是创建一个矩形区域，该区域围绕锚点，并根据清除距离定义了矩形的大小。
// 矩形的四个角点（左上，右上，左下，右下）首先在局部坐标系中定义，然后转换到绝对坐标系中。
// 这样定义的矩形用于限制优化后的轨迹点，确保它们不会偏离预定路径点太远，同时考虑到车辆的尺寸和安全距离。
ConstrainRectangle EBPathOptimizer::getConstrainRectangle(
  const Anchor & anchor, const double clearance) const
{
  ConstrainRectangle constrain_range;
  AC_ROS::geometry_msgs::msg::Point top_left;
  top_left.x = clearance;
  top_left.y = clearance;
  // 将左上角点转换为绝对坐标系中的点
  constrain_range.top_left = geometry_utils::transformToAbsoluteCoordinate2D(top_left, anchor.pose);
  AC_ROS::geometry_msgs::msg::Point top_right;
  top_right.x = clearance;
  top_right.y = -1 * clearance;
  constrain_range.top_right =
    geometry_utils::transformToAbsoluteCoordinate2D(top_right, anchor.pose);
  AC_ROS::geometry_msgs::msg::Point bottom_left;
  bottom_left.x = -1 * clearance;
  bottom_left.y = clearance;
  constrain_range.bottom_left =
    geometry_utils::transformToAbsoluteCoordinate2D(bottom_left, anchor.pose);
  AC_ROS::geometry_msgs::msg::Point bottom_right;
  bottom_right.x = -1 * clearance;
  bottom_right.y = -1 * clearance;
  constrain_range.bottom_right =
    geometry_utils::transformToAbsoluteCoordinate2D(bottom_right, anchor.pose);
  // 返回生成的约束矩形
  return constrain_range;
}

ConstrainRectangle EBPathOptimizer::getConstrainRectangle(
  const Anchor & anchor, const double min_x, const double max_x, const double min_y,
  const double max_y) const
{
  ConstrainRectangle rect;
  rect.top_left = tier4_autoware_utils::calcOffsetPose(anchor.pose, max_x, max_y, 0.0).position;
  rect.top_right = tier4_autoware_utils::calcOffsetPose(anchor.pose, max_x, min_y, 0.0).position;
  rect.bottom_left = tier4_autoware_utils::calcOffsetPose(anchor.pose, min_x, max_y, 0.0).position;
  rect.bottom_right = tier4_autoware_utils::calcOffsetPose(anchor.pose, min_x, min_y, 0.0).position;
  return rect;
}
