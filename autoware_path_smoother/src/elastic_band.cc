// Copyright 2023 TIER IV, Inc.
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

#include "autoware/path_smoother/elastic_band.h"

#include "autoware/motion_utils/trajectory/conversion.h"
#include "autoware/motion_utils/trajectory/trajectory.h"
#include "autoware/path_smoother/type_alias.h"
#include "autoware/path_smoother/utils/geometry_utils.h"
#include "autoware/path_smoother/utils/trajectory_utils.h"

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <Eigen/Core>
#include <Eigen/Sparse>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <tuple>
#include <vector>

using namespace migration_utils;
using namespace transform_frame_ac;


namespace autoware::path_smoother
{
namespace
{
  Eigen::SparseMatrix<double> makePMatrix(const int num_points)
  {
    std::vector<Eigen::Triplet<double>> triplet_vec;
    const auto assign_value_to_triplet_vec =
      [&](const double row, const double column, const double value) {
        triplet_vec.push_back(Eigen::Triplet<double>(row, column, value));
        triplet_vec.push_back(Eigen::Triplet<double>(row + num_points, column + num_points, value));
      };
  
    for (int r = 0; r < num_points; ++r) {
      for (int c = 0; c < num_points; ++c) {
        if (r == c) {
          if (r == 0 || r == num_points - 1) {
            assign_value_to_triplet_vec(r, c, 1.0);
          } else if (r == 1 || r == num_points - 2) {
            assign_value_to_triplet_vec(r, c, 5.0);
          } else {
            assign_value_to_triplet_vec(r, c, 6.0);
          }
        } else if (std::abs(c - r) == 1) {
          if (r == 0 || r == num_points - 1 || c == 0 || c == num_points - 1) {
            assign_value_to_triplet_vec(r, c, -2.0);
          } else {
            assign_value_to_triplet_vec(r, c, -4.0);
          }
        } else if (std::abs(c - r) == 2) {
          assign_value_to_triplet_vec(r, c, 1.0);
        } else {
          assign_value_to_triplet_vec(r, c, 0.0);
        }
      }
    }
  
    Eigen::SparseMatrix<double> sparse_mat(num_points * 2, num_points * 2);
    sparse_mat.setFromTriplets(triplet_vec.begin(), triplet_vec.end());
    return sparse_mat;
  }
  
  std::vector<double> toStdVector(const Eigen::VectorXd & eigen_vec)
  {
    return {eigen_vec.data(), eigen_vec.data() + eigen_vec.rows()};
  }
  
  AC_ROS::std_msgs::msg::Header createHeader(const Time & now)
  {
    AC_ROS::std_msgs::msg::Header header;
    header.frame_id = "map";
    header.stamp = now;
    return header;
  }
}  // namespace

  EBPathSmoother::EBParam::EBParam(CSClient& cli)
{
  {  // option
    enable_warm_start = cli.get({PathSmoother, "elastic_band_option_enable_warm_start"});
    enable_optimization_validation =
      cli.get({PathSmoother, "elastic_band_option_enable_optimization_validation"});
  }

  {  // common
    delta_arc_length = cli.get({PathSmoother, "elastic_band_common_delta_arc_length"});
    num_points = cli.get({PathSmoother, "elastic_band_common_num_points"});
  }

  {  // clearance
    num_joint_points = cli.get({PathSmoother, "elastic_band_clearance_num_joint_points"});
    clearance_for_fix = cli.get({PathSmoother, "elastic_band_clearance_clearance_for_fix"});
    clearance_for_joint =
      cli.get({PathSmoother, "elastic_band_clearance_clearance_for_joint"});
    clearance_for_smooth =
      cli.get({PathSmoother, "elastic_band_clearance_clearance_for_smooth"});
  }

  {  // weight
    smooth_weight = cli.get({PathSmoother, "elastic_band_weight_smooth_weight"});
    lat_error_weight = cli.get({PathSmoother, "elastic_band_weight_lat_error_weight"});
  }

  {  // qp
    qp_param.max_iteration = cli.get({PathSmoother, "elastic_band_qp_max_iteration"});
    qp_param.eps_abs = cli.get({PathSmoother, "elastic_band_qp_eps_abs"});
    qp_param.eps_rel = cli.get({PathSmoother, "elastic_band_qp_eps_rel"});
  }

  // validation
  max_validation_error = cli.get({PathSmoother, "elastic_band_validation_max_error"});
}

void EBPathSmoother::EBParam::onParam(const CSValue& changedValue)
{
  {  // option
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_option_enable_warm_start"){
      bool get_value_ = changedValue.getBool(enable_warm_start);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_option_enable_optimization_validation"){
      bool get_value_ = changedValue.getBool(enable_optimization_validation);
    }
  }

  {  // common
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_common_delta_arc_length"){
      bool get_value_ = changedValue.getDouble(delta_arc_length);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_common_num_points"){
      bool get_value_ = changedValue.getInt(num_points);
    }
  }

  {  // clearance
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_clearance_num_joint_points"){
      bool get_value_ = changedValue.getInt(num_joint_points);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_clearance_clearance_for_fix"){
      bool get_value_ = changedValue.getDouble(clearance_for_fix);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_clearance_clearance_for_joint"){
      bool get_value_ = changedValue.getDouble(clearance_for_joint);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_clearance_clearance_for_smooth"){
      bool get_value_ = changedValue.getDouble(clearance_for_smooth);
    }
  }

  {  // weight
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_weight_smooth_weight"){
      bool get_value_ = changedValue.getDouble(smooth_weight);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_weight_lat_error_weight"){
      bool get_value_ = changedValue.getDouble(lat_error_weight);
    }
  }

  {  // qp
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_qp_max_iteration"){
      bool get_value_ = changedValue.getInt(qp_param.max_iteration);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_qp_eps_abs"){
      bool get_value_ = changedValue.getDouble(qp_param.eps_abs);
    }
    if (changedValue.getSpace() == PathSmoother 
      && changedValue.getKey() == "elastic_band_qp_eps_rel"){
      bool get_value_ = changedValue.getDouble(qp_param.eps_rel);
    }
  }

  // validation
  if (changedValue.getSpace() == PathSmoother 
    && changedValue.getKey() == "elastic_band_validation_max_error"){
    bool get_value_ = changedValue.getDouble(max_validation_error);
  }
}

/** \brief 处理 LateralOffset JSON spec，替换 domain_id */
void EBPathSmoother::processDebugEBTrajPubJsonSpec() {
  using namespace acfw::rte;

  const char* spec_template = R"(
    {
      "name": "DebugEBTrajPub",
      "role": "server",
      "type": "autoware_planning_msgs::msg::Trajectory",
      "class": "event",
      "endpoints": [
        {
          "type": "dds",
          "config": {
            "topic": "rt/elastic_band_smoother/debug/eb_traj",
            "domain": 0
          }
        }
      ],
      "heartbeat_interval": 1000,
      "heartbeat_timeout": 3000,
      "meta": "{\"endpoint_auto_select\":false}"
    }
  )";

  std::string err;
  auto original = utils::Json::parse(spec_template, err);
  if (!err.empty()) {
    ErrorLog("Failed to parse JSON spec: %s", err.c_str());
    return;
  }

  auto root = original.objectItems();
  auto endpoints = root["endpoints"].arrayItems();

  if (!endpoints.empty()) {
    utils::Json::Array newEndpoints;
    for (auto& endpoint : endpoints) {
      utils::Json::Object newEndpoint;
      newEndpoint["type"] = endpoint["type"];
      utils::Json::Object newEndpoint_config;

      auto original_config = endpoint["config"].objectItems();
      newEndpoint_config["topic"] = original_config["topic"];
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  spec_1 = utils::Json(root).dump();
  InfoLog("DebugEBTrajPub spec: %s", spec_1.c_str());
}

//It will be called when the state of the service is changed
void EBPathSmoother::onDebugEBTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider autoware_planning_msgs::msg::onDebugEBTrajPubState is called with state = %d.", static_cast<int>(state));
}

//It will be called when the body context is initialized
bool EBPathSmoother::initDebugEBTrajPub()
{
  processDebugEBTrajPubJsonSpec();
  auto res = m_debug_eb_traj_pub_Provider.create(spec_1.c_str(), *this);
  if (res == acfw::cm::Result::OK)
  {
    m_debug_eb_traj_pub_Provider.enableStateInSchedule();
    m_debug_eb_traj_pub_Provider.enablePolicy(comm::DispatchPolicy::Default);
    m_debug_eb_traj_pub_Provider.setPriority(comm::Priority::Medium);
    m_debug_eb_traj_pub_Provider.setWeight(1);
    m_debug_eb_traj_pub_Provider.registerHandler<acfw::cm::Service::State>(
      utils::FunctionBuilder(&EBPathSmoother::onDebugEBTrajPubState, *this));
    res = m_debug_eb_traj_pub_Provider.start();
  }
  else
  {
    ErrorLog("Fails to create event provider service.");
  }
  return res == acfw::cm::Result::OK;
}

/** \brief 处理 DebugEBFixedTrajPub JSON spec，替换 domain_id */
void EBPathSmoother::processDebugEBFixedTrajPubJsonSpec() {
  using namespace acfw::rte;

  const char* spec_template = R"(
    {
      "name": "DebugEBFixedTrajPub",
      "role": "server",
      "type": "autoware_planning_msgs::msg::Trajectory",
      "class": "event",
      "endpoints": [
        {
          "type": "dds",
          "config": {
            "topic": "rt/elastic_band_smoother/debug/eb_fixed_traj",
            "domain": 0
          }
        }
      ],
      "heartbeat_interval": 1000,
      "heartbeat_timeout": 3000,
      "meta": "{\"endpoint_auto_select\":false}"
    }
  )";

  std::string err;
  auto original = utils::Json::parse(spec_template, err);
  if (!err.empty()) {
    ErrorLog("Failed to parse JSON spec: %s", err.c_str());
    return;
  }

  auto root = original.objectItems();
  auto endpoints = root["endpoints"].arrayItems();

  if (!endpoints.empty()) {
    utils::Json::Array newEndpoints;
    for (auto& endpoint : endpoints) {
      utils::Json::Object newEndpoint;
      newEndpoint["type"] = endpoint["type"];
      utils::Json::Object newEndpoint_config;

      auto original_config = endpoint["config"].objectItems();
      newEndpoint_config["topic"] = original_config["topic"];
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  spec_2 = utils::Json(root).dump();
  InfoLog("DebugEBFixedTrajPub spec: %s", spec_2.c_str());
}

//It will be called when the state of the service is changed
void EBPathSmoother::onDebugEBFixedTrajPubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
  InfoLog("State:EventProvider autoware_planning_msgs::msg::onDebugEBFixedTrajPubState is called with state = %d.", static_cast<int>(state));
}

//It will be called when the body context is initialized
bool EBPathSmoother::initDebugEBFixedTrajPub()
{
  processDebugEBFixedTrajPubJsonSpec();
  auto res = m_debug_eb_fixed_traj_pub_Provider.create(spec_2.c_str(), *this);
  if (res == acfw::cm::Result::OK)
  {
    m_debug_eb_fixed_traj_pub_Provider.enableStateInSchedule();
    m_debug_eb_fixed_traj_pub_Provider.enablePolicy(comm::DispatchPolicy::Default);
    m_debug_eb_fixed_traj_pub_Provider.setPriority(comm::Priority::Medium);
    m_debug_eb_fixed_traj_pub_Provider.setWeight(1);
    m_debug_eb_fixed_traj_pub_Provider.registerHandler<acfw::cm::Service::State>(
      utils::FunctionBuilder(&EBPathSmoother::onDebugEBFixedTrajPubState, *this));
    res = m_debug_eb_fixed_traj_pub_Provider.start();
  }
  else
  {
    ErrorLog("Fails to create event provider service.");
  }
  return res == acfw::cm::Result::OK;
}

EBPathSmoother::EBPathSmoother(
  exec::Runnable& r, const bool enable_debug_info, const EgoNearestParam ego_nearest_param,
  const CommonParam & common_param, const std::shared_ptr<TimeKeeper> time_keeper_ptr,CSClient& cli,int domain_id)
: exec::Module(r),
  enable_debug_info_(enable_debug_info),
  ego_nearest_param_(ego_nearest_param),
  common_param_(common_param),
  time_keeper_ptr_(time_keeper_ptr),
  domain_id_(domain_id)
{
  // eb param
  eb_param_ = EBParam(cli);

  std::cout << "EBPathSmoother::EBPathSmoother() OK " << std::endl;
}

void EBPathSmoother::onParam(const CSValue& changedValue)
{
  eb_param_.onParam(changedValue);
}

void EBPathSmoother::initialize(const bool enable_debug_info, const CommonParam & common_param)
{
  enable_debug_info_ = enable_debug_info;
  common_param_ = common_param;
}

void EBPathSmoother::resetPreviousData()
{
  prev_eb_traj_points_ptr_ = nullptr;
}

std::vector<TrajectoryPoint> EBPathSmoother::smoothTrajectory(
  const std::vector<TrajectoryPoint> & traj_points, const AC_ROS::geometry_msgs::msg::Pose & ego_pose)
{
  time_keeper_ptr_->tic(__func__);

  const auto get_prev_eb_traj_points = [&]() {
    if (prev_eb_traj_points_ptr_) {
      return *prev_eb_traj_points_ptr_;
    }
    return traj_points;
  };

  // 1. crop trajectory
  const double forward_traj_length = eb_param_.num_points * eb_param_.delta_arc_length;
  const double backward_traj_length = common_param_.output_backward_traj_length;

  const size_t ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(traj_points, ego_pose, ego_nearest_param_);
  const auto cropped_traj_points = autoware::motion_utils::cropPoints(
    traj_points, ego_pose.position, ego_seg_idx, forward_traj_length, backward_traj_length);

  // check if goal is contained in cropped_traj_points
  const bool is_goal_contained =
    geometry_utils::isSamePoint(cropped_traj_points.back(), traj_points.back());

  // 2. insert fixed point
  // NOTE: This should be after cropping trajectory so that fixed point will not be cropped.
  const auto traj_points_with_fixed_point = insertFixedPoint(cropped_traj_points);

  // 3. resample trajectory with delta_arc_length
  const auto resampled_traj_points = [&]() {
    // NOTE: If the interval of points is not constant, the optimization is sometimes unstable.
    //       Therefore, we do not resample a stop point here.
    auto tmp_traj_points = trajectory_utils::resampleTrajectoryPointsWithoutStopPoint(
      traj_points_with_fixed_point, eb_param_.delta_arc_length);

    // NOTE: The front point is previous optimized one, and the others are the input ones.
    //       There may be a lateral error between the points, which makes orientation unexpected.
    //       Therefore, the front pose is updated after resample.
    tmp_traj_points.front().pose = traj_points_with_fixed_point.front().pose;
    return tmp_traj_points;
  }();

  // 4. pad trajectory points
  const auto [padded_traj_points, pad_start_idx] = getPaddedTrajectoryPoints(resampled_traj_points);

  // 5. update constraint for elastic band's QP
  updateConstraint(padded_traj_points, is_goal_contained, pad_start_idx);

  // 6. get optimization result
  const auto optimized_points = calcSmoothedTrajectory();
  if (!optimized_points) {
    InfoLog("return std::nullopt since smoothing failed");
    return get_prev_eb_traj_points();
  }

  // 7. convert optimization result to trajectory
  const auto eb_traj_points =
    convertOptimizedPointsToTrajectory(*optimized_points, padded_traj_points, pad_start_idx);
  if (!eb_traj_points) {
    WarnLog("return std::nullopt since x or y error is too large");
    return get_prev_eb_traj_points();
  }

  prev_eb_traj_points_ptr_ = std::make_shared<std::vector<TrajectoryPoint>>(*eb_traj_points);

  // 8. publish eb trajectory
  const auto eb_traj =
    autoware::motion_utils::convertToTrajectory(*eb_traj_points, createHeader(migration_utils::getTimeStampNow()));

  ACRT::autoware_planning_msgs::msg::Trajectory eb_traj_msg;
  eb_traj_msg.header = eb_traj.header;
  eb_traj_msg.points = eb_traj.points;
  m_debug_eb_traj_pub_Provider.sendEvent(&eb_traj_msg);

  time_keeper_ptr_->toc(__func__, "      ");
  return *eb_traj_points;
}

std::vector<TrajectoryPoint> EBPathSmoother::insertFixedPoint(
  const std::vector<TrajectoryPoint> & traj_points) const
{
  time_keeper_ptr_->tic(__func__);

  if (!prev_eb_traj_points_ptr_) {
    return traj_points;
  }

  auto traj_points_with_fixed_point = traj_points;
  // replace the front pose with previous points
  trajectory_utils::updateFrontPointForFix(
    traj_points_with_fixed_point, *prev_eb_traj_points_ptr_, eb_param_.delta_arc_length,
    ego_nearest_param_);

  time_keeper_ptr_->toc(__func__, "        ");
  return traj_points_with_fixed_point;
}

std::tuple<std::vector<TrajectoryPoint>, size_t> EBPathSmoother::getPaddedTrajectoryPoints(
  const std::vector<TrajectoryPoint> & traj_points) const
{
  time_keeper_ptr_->tic(__func__);

  const size_t pad_start_idx =
    std::min(static_cast<size_t>(eb_param_.num_points), traj_points.size());

  std::vector<TrajectoryPoint> padded_traj_points;
  for (size_t i = 0; i < static_cast<size_t>(eb_param_.num_points); ++i) {
    const size_t point_idx = i < pad_start_idx ? i : pad_start_idx - 1;
    padded_traj_points.push_back(traj_points.at(point_idx));
  }

  time_keeper_ptr_->toc(__func__, "        ");
  return {padded_traj_points, pad_start_idx};
}

void EBPathSmoother::updateConstraint(
  const std::vector<TrajectoryPoint> & traj_points, const bool is_goal_contained,
  const int pad_start_idx)
{
  time_keeper_ptr_->tic(__func__);

  const auto & p = eb_param_;

  std::vector<TrajectoryPoint> debug_fixed_traj_points;  // for debug

  const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(p.num_points, p.num_points);
  std::vector<double> upper_bound(p.num_points, 0.0);
  std::vector<double> lower_bound(p.num_points, 0.0);
  for (size_t i = 0; i < static_cast<size_t>(p.num_points); ++i) {
    const double constraint_segment_length = [&]() {
      if (i == 0) {
        // NOTE: Only first point can be fixed since there is a lateral deviation
        //       between the two points.
        //       The front point is previous optimized one, and the others are the input ones.
        return p.clearance_for_fix;
      }
      if (is_goal_contained) {
        // NOTE: fix goal and its previous pose to keep goal orientation
        if (p.num_points - 2 <= static_cast<int>(i) || pad_start_idx - 2 <= static_cast<int>(i)) {
          return p.clearance_for_fix;
        }
      }
      if (i < static_cast<size_t>(p.num_joint_points) + 1) {  // 1 is added since index 0 is fixed
                                                              // point
        return p.clearance_for_joint;
      }
      return p.clearance_for_smooth;
    }();

    upper_bound.at(i) = constraint_segment_length;
    lower_bound.at(i) = -constraint_segment_length;

    if (constraint_segment_length == 0.0) {
      debug_fixed_traj_points.push_back(traj_points.at(i));
    }
  }

  Eigen::VectorXd x_mat(2 * p.num_points);
  std::vector<Eigen::Triplet<double>> theta_triplet_vec;
  for (size_t i = 0; i < static_cast<size_t>(p.num_points); ++i) {
    x_mat(i) = traj_points.at(i).pose.position.x;
    x_mat(i + p.num_points) = traj_points.at(i).pose.position.y;

    const double yaw = tf2::getYaw(traj_points.at(i).pose.orientation);
    theta_triplet_vec.push_back(Eigen::Triplet<double>(i, i, -std::sin(yaw)));
    theta_triplet_vec.push_back(Eigen::Triplet<double>(i, i + p.num_points, std::cos(yaw)));
  }
  Eigen::SparseMatrix<double> sparse_theta_mat(p.num_points, 2 * p.num_points);
  sparse_theta_mat.setFromTriplets(theta_triplet_vec.begin(), theta_triplet_vec.end());

  // calculate P
  const Eigen::SparseMatrix<double> raw_P_for_smooth = p.smooth_weight * makePMatrix(p.num_points);
  const Eigen::MatrixXd theta_P_mat = sparse_theta_mat * raw_P_for_smooth;
  const Eigen::MatrixXd P_for_smooth = theta_P_mat * sparse_theta_mat.transpose();
  const Eigen::MatrixXd P_for_lat_error =
    p.lat_error_weight * Eigen::MatrixXd::Identity(p.num_points, p.num_points);
  const Eigen::MatrixXd P = P_for_smooth + P_for_lat_error;

  // calculate q
  const Eigen::VectorXd raw_q_for_smooth = theta_P_mat * x_mat;
  const auto q = toStdVector(raw_q_for_smooth);

  if (p.enable_warm_start && osqp_solver_ptr_) {
    osqp_solver_ptr_->updateP(P);
    osqp_solver_ptr_->updateQ(q);
    osqp_solver_ptr_->updateA(A);
    osqp_solver_ptr_->updateBounds(lower_bound, upper_bound);
    osqp_solver_ptr_->updateEpsRel(p.qp_param.eps_rel);
  } else {
    osqp_solver_ptr_ = std::make_unique<autoware::osqp_interface::OSQPInterface>(
      P, A, q, lower_bound, upper_bound, p.qp_param.eps_abs);
    osqp_solver_ptr_->updateEpsRel(p.qp_param.eps_rel);
    osqp_solver_ptr_->updateEpsAbs(p.qp_param.eps_abs);
    osqp_solver_ptr_->updateMaxIter(p.qp_param.max_iteration);
  }

  // publish fixed trajectory
  const auto eb_fixed_traj = autoware::motion_utils::convertToTrajectory(
    debug_fixed_traj_points, createHeader(migration_utils::getTimeStampNow()));
    
  ACRT::autoware_planning_msgs::msg::Trajectory eb_fixed_traj_msg;
  eb_fixed_traj_msg.header = eb_fixed_traj.header;
  eb_fixed_traj_msg.points = eb_fixed_traj.points;
  m_debug_eb_fixed_traj_pub_Provider.sendEvent(&eb_fixed_traj_msg);

  time_keeper_ptr_->toc(__func__, "        ");
}

std::optional<std::vector<double>> EBPathSmoother::calcSmoothedTrajectory()
{
  time_keeper_ptr_->tic(__func__);

  // solve QP
  const auto result = osqp_solver_ptr_->optimize();
  const auto optimized_points = result.primal_solution;

  const auto status = result.solution_status;

  // check status
  if (status != 1) {
    osqp_solver_ptr_->logUnsolvedStatus("[EB]");
    return std::nullopt;
  }
  const auto has_nan = std::any_of(
    optimized_points.begin(), optimized_points.end(), [](const auto v) { return std::isnan(v); });
  if (has_nan) {
    WarnLog("optimization failed: result contains NaN values");
    return std::nullopt;
  }

  time_keeper_ptr_->toc(__func__, "        ");
  return optimized_points;
}

std::optional<std::vector<TrajectoryPoint>> EBPathSmoother::convertOptimizedPointsToTrajectory(
  const std::vector<double> & optimized_points, const std::vector<TrajectoryPoint> & traj_points,
  const int pad_start_idx) const
{
  time_keeper_ptr_->tic(__func__);

  std::vector<TrajectoryPoint> eb_traj_points;

  // update only x and y
  for (size_t i = 0; i < static_cast<size_t>(pad_start_idx); ++i) {
    const double lat_offset = optimized_points.at(i);

    // validate optimization result
    if (eb_param_.enable_optimization_validation) {
      if (eb_param_.max_validation_error < std::abs(lat_offset)) {
        return std::nullopt;
      }
    }

    auto eb_traj_point = traj_points.at(i);
    eb_traj_point.pose = autoware_utils::calc_offset_pose(eb_traj_point.pose, 0.0, lat_offset, 0.0);
    eb_traj_points.push_back(eb_traj_point);
  }

  // update orientation
  autoware::motion_utils::insertOrientation(eb_traj_points, true);

  time_keeper_ptr_->toc(__func__, "        ");
  return eb_traj_points;
}
}  // namespace autoware::path_smoother
