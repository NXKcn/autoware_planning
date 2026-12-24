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

#ifndef AUTOWARE__PATH_OPTIMIZER__REPLAN_CHECKER_HPP_
#define AUTOWARE__PATH_OPTIMIZER__REPLAN_CHECKER_HPP_

#include "autoware/path_optimizer/common_structs.h"
#include "autoware/path_optimizer/mpt_optimizer.h"
#include "autoware/path_optimizer/type_alias.h"

#include "time_utils/time_utils.h"
#include "builtin_interfaces.h"

#include <memory>
#include <vector>

using namespace migration_utils;
using AC_ROS::builtin_interfaces::msg::Time;

namespace autoware::path_optimizer
{
class ReplanChecker
{
public:
  explicit ReplanChecker(CSClient& cs_cli_,const EgoNearestParam & ego_nearest_param);
  
  void onParam(const CSValue& changedValue);

  bool isResetRequired(const PlannerData & planner_data) const;

  bool isReplanRequired(const PlannerData & planner_data, const Time & current_time) const;

  void updateData(
    const PlannerData & planner_data, const bool is_replan_required,
    const Time & current_time);

private:
  EgoNearestParam ego_nearest_param_;

  // previous variables for isResetRequired
  std::shared_ptr<std::vector<TrajectoryPoint>> prev_traj_points_ptr_{nullptr};
  std::shared_ptr<AC_ROS::geometry_msgs::msg::Pose> prev_ego_pose_ptr_{nullptr};

  // previous variable for isReplanRequired
  std::shared_ptr<Time> prev_replanned_time_ptr_{nullptr};

  // algorithm parameters
  double max_path_shape_around_ego_lat_dist_;
  double max_path_shape_forward_lat_dist_;
  double max_path_shape_forward_lon_dist_;
  double max_ego_moving_dist_;
  double max_goal_moving_dist_;
  double max_delta_time_sec_;

  bool isPathAroundEgoChanged(
    const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const;
  bool isPathForwardChanged(
    const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const;
  bool isPathGoalChanged(
    const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const;
};
}  // namespace autoware::path_optimizer

#endif  // AUTOWARE__PATH_OPTIMIZER__REPLAN_CHECKER_HPP_
