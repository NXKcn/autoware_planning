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

#ifndef AUTOWARE__PATH_SMOOTHER__ELASTIC_BAND_HPP_
#define AUTOWARE__PATH_SMOOTHER__ELASTIC_BAND_HPP_
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include "autoware/osqp_interface/osqp_interface.h"
#include "autoware/path_smoother/common_structs.h"
#include "autoware/path_smoother/type_alias.h"

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include "autoware_planning_msgs_ros2_event.h"

#include "time_utils/time_utils.h"
#include "builtin_interfaces.h"

#include <Eigen/Core>

#include <memory>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

using namespace acfw::rte;
using namespace acfw::cs::client;
using namespace migration_utils;
using namespace transform_frame_ac;
using AC_ROS::builtin_interfaces::msg::Time;

namespace autoware::path_smoother
{
class EBPathSmoother: public exec::Module
{
public:
  EBPathSmoother(exec::Runnable& r, 
    const bool enable_debug_info, const EgoNearestParam ego_nearest_param,
    const CommonParam & common_param, const std::shared_ptr<TimeKeeper> time_keeper_ptr,CSClient& cli,int domain_id);

  std::vector<TrajectoryPoint> smoothTrajectory(
    const std::vector<TrajectoryPoint> & traj_points, const AC_ROS::geometry_msgs::msg::Pose & ego_pose);

  void initialize(const bool enable_debug_info, const CommonParam & common_param);
  void resetPreviousData();
  void onParam(const CSValue& changedValue);

  bool startup(){
    if (!initDebugEBTrajPub()){
        ErrorLog("failed to init initDebugEBTrajPub");
        return false;
    }
    if (!initDebugEBFixedTrajPub()){
        ErrorLog("failed to init initDebugEBFixedTrajPub");
        return false;
    }
    return true;
  }
private:
  struct EBParam
  {
    // qp
    struct QPParam
    {
      int max_iteration;
      double eps_abs;
      double eps_rel;
    };

    EBParam() = default;
    explicit EBParam(CSClient& cli);
    void onParam(const CSValue& changedValue);

    // option
    bool enable_warm_start;
    bool enable_optimization_validation;

    // common
    double delta_arc_length;
    int num_points;

    // clearance
    int num_joint_points;
    double clearance_for_fix;
    double clearance_for_joint;
    double clearance_for_smooth;

    // weight
    double smooth_weight;
    double lat_error_weight;

    // qp
    QPParam qp_param;

    // validation
    double max_validation_error;
  };

  struct Constraint2d
  {
    struct Constraint
    {
      Eigen::Vector2d coef;
      double upper_bound;
      double lower_bound;
    };

    Constraint lon;
    Constraint lat;
  };

  // domain ID and processed spec
  int domain_id_;
  std::string spec_1;
  std::string spec_2;

  // arguments
  bool enable_debug_info_;
  EgoNearestParam ego_nearest_param_;
  CommonParam common_param_;
  EBParam eb_param_;
  mutable std::shared_ptr<TimeKeeper> time_keeper_ptr_;

  void onDebugEBTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  bool initDebugEBTrajPub();
  void onDebugEBFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  bool initDebugEBFixedTrajPub();
  void processDebugEBTrajPubJsonSpec();
  void processDebugEBFixedTrajPubJsonSpec();

  // publisher
  mutable comm::SOAService<ACRT::autoware_planning_msgs::msg::TrajectoryProvider> m_debug_eb_traj_pub_Provider;
  mutable comm::SOAService<ACRT::autoware_planning_msgs::msg::TrajectoryProvider> m_debug_eb_fixed_traj_pub_Provider;

  std::unique_ptr<autoware::osqp_interface::OSQPInterface> osqp_solver_ptr_;
  std::shared_ptr<std::vector<TrajectoryPoint>> prev_eb_traj_points_ptr_{nullptr};

  std::vector<TrajectoryPoint> insertFixedPoint(
    const std::vector<TrajectoryPoint> & traj_point) const;

  std::tuple<std::vector<TrajectoryPoint>, size_t> getPaddedTrajectoryPoints(
    const std::vector<TrajectoryPoint> & traj_points) const;

  void updateConstraint(
    const std::vector<TrajectoryPoint> & traj_points, const bool is_goal_contained,
    const int pad_start_idx);

  std::optional<std::vector<double>> calcSmoothedTrajectory();

  std::optional<std::vector<TrajectoryPoint>> convertOptimizedPointsToTrajectory(
    const std::vector<double> & optimized_points, const std::vector<TrajectoryPoint> & traj_points,
    const int pad_start_idx) const;
};
}  // namespace autoware::path_smoother

#endif  // AUTOWARE__PATH_SMOOTHER__ELASTIC_BAND_HPP_
