// Copyright 2021 Tier IV, Inc.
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

#ifndef MOTION_VELOCITY_SMOOTHER__RESAMPLE_HPP_
#define MOTION_VELOCITY_SMOOTHER__RESAMPLE_HPP_

#include "motion_utils/trajectory/trajectory.h"
#include "motion_velocity_smoother/trajectory_utils.h"

#include "autoware_auto_planning_msgs_ros2_event.h"
#include "geometry_msgs_ros2_event.h"

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include "boost/optional.hpp"

#include <vector>

namespace motion_velocity_smoother
{
inline constexpr char CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE[]
    = "planning__motion_velocity_smoother";

namespace resampling
{
using AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint;
using TrajectoryPoints
    = std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>;

struct ResampleParam
{
    double max_trajectory_length;  // max length of the objective trajectory for
                                   // resample
    double min_trajectory_length;  // min length of the objective trajectory for
                                   // resample
    double resample_time;  // max time to calculate trajectory length
    double dense_resample_dt;  // resample time interval for dense sampling [s]
    double dense_min_interval_distance;  // minimum points-interval length for
                                         // dense sampling [m]
    double sparse_resample_dt;  // resample time interval for sparse sampling
                                // [s]
    double sparse_min_interval_distance;  // minimum points-interval length for
                                          // sparse sampling [m]
};

struct ResampleParamCS
{
    double max_trajectory_length = 200.0;  // max length of the objective trajectory for resample
    double min_trajectory_length = 30.0;   // min length of the objective trajectory for resample
    double resample_time = 10.0;           // max time to calculate trajectory length
    double dense_resample_dt = 0.1;        // resample time interval for dense sampling [s]
    double dense_min_interval_distance = 0.1;  // minimum points-interval length for dense sampling [m]
    double sparse_resample_dt = 0.5;       // resample time interval for sparse sampling [s]
    double sparse_min_interval_distance = 0.5;  // minimum points-interval length for sparse sampling [m]
    
    void updateParams()
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "max_trajectory_length"});
        max_trajectory_length = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "min_trajectory_length"});
        min_trajectory_length = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "resample_time"});
        resample_time = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "dense_resample_dt"});
        dense_resample_dt = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "dense_min_interval_distance"});
        dense_min_interval_distance = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "sparse_resample_dt"});
        sparse_resample_dt = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "sparse_min_interval_distance"});
        sparse_min_interval_distance = csValue;
    }
    
    ResampleParam toResampleParam()
    {
        updateParams();
        return {
            max_trajectory_length,
            min_trajectory_length,
            resample_time,
            dense_resample_dt,
            dense_min_interval_distance,
            sparse_resample_dt,
            sparse_min_interval_distance,
        };
    }
};

struct PostResampleParamCS
{
    double max_trajectory_length = 200.0;  // max length of the objective trajectory for resample
    double min_trajectory_length = 30.0;   // min length of the objective trajectory for resample
    double resample_time = 10.0;           // max time to calculate trajectory length
    double dense_resample_dt = 0.1;        // resample time interval for dense sampling [s]
    double dense_min_interval_distance = 0.1;  // minimum points-interval length for dense sampling [m]
    double sparse_resample_dt = 0.5;       // resample time interval for sparse sampling [s]
    double sparse_min_interval_distance = 0.5;  // minimum points-interval length for sparse sampling [m]
    
    void updateParams()
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_max_trajectory_length"});
        max_trajectory_length = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_min_trajectory_length"});
        min_trajectory_length = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_resample_time"});
        resample_time = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_dense_resample_dt"});
        dense_resample_dt = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_dense_min_interval_distance"});
        dense_min_interval_distance = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_sparse_resample_dt"});
        sparse_resample_dt = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "post_sparse_min_interval_distance"});
        sparse_min_interval_distance = csValue;
    }
    
    ResampleParam toResampleParam()
    {
        updateParams();
        return {
            max_trajectory_length,
            min_trajectory_length,
            resample_time,
            dense_resample_dt,
            dense_min_interval_distance,
            sparse_resample_dt,
            sparse_min_interval_distance,
        };
    }
};

TrajectoryPoints resampleTrajectory(const TrajectoryPoints& input,
    const double v_current,
    const AC_ROS::geometry_msgs::msg::Pose& current_pose,
    const double nearest_dist_threshold,
    const double nearest_yaw_threshold,
    const ResampleParam& param,
    const bool use_zoh_for_v = true);

TrajectoryPoints resampleTrajectory(const TrajectoryPoints& input,
    const AC_ROS::geometry_msgs::msg::Pose& current_pose,
    const double nearest_dist_threshold,
    const double nearest_yaw_threshold,
    const ResampleParam& param,
    const double nominal_ds,
    const bool use_zoh_for_v = true);
}  // namespace resampling


}  // namespace motion_velocity_smoother

#endif  // MOTION_VELOCITY_SMOOTHER__RESAMPLE_HPP_
