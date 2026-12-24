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

#include "motion_velocity_smootherBase.h"
#include "motion_utils/trajectory/tmp_conversion.h"
#include "motion_utils/trajectory/trajectory.h"
#include "motion_velocity_smoother/resample.h"
#include "motion_velocity_smoother/smoother/analytical_jerk_constrained_smoother/analytical_jerk_constrained_smoother.h"
#include "motion_velocity_smoother/smoother/jerk_filtered_smoother.h"
#include "motion_velocity_smoother/smoother/l2_pseudo_jerk_smoother.h"
#include "motion_velocity_smoother/smoother/linf_pseudo_jerk_smoother.h"
#include "motion_velocity_smoother/smoother/smoother_base.h"
#include "motion_velocity_smoother/trajectory_utils.h"
#include "osqp_interface/osqp_interface.h"
#include "transform_frame_ac/tf2/utils.h"
// #include "tf2_ros/transform_listener.h"
#include "tier4_autoware_utils/geometry/geometry.h"
#include "tier4_autoware_utils/math/unit_conversion.h"
#include "tier4_autoware_utils/ros/self_pose_listener.h"
#include "tier4_autoware_utils/system/stop_watch.h"

      // temporary

#include <iostream>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <mutex>

#include "std_msgs.h"
#include "builtin_interfaces.h"


#include "nav_msgs.h"
#include "autoware_auto_planning_msgs.h"

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

using namespace acfw::rte;

namespace motion_velocity_smoother
{
    struct Motion
    {
        double vel = 0.0;
        double acc = 0.0;
    };
    using TrajectoryPoints = std::vector<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint>;


    class Motion_velocity_smoother : public Motion_velocity_smootherBase
    {
    public:
        using Motion_velocity_smootherBase::Motion_velocity_smootherBase;

        Motion_velocity_smoother(acfw::rte::exec::Runnable::RunnableId runnableId,
        std::string runnableConfig);

        ~Motion_velocity_smoother() noexcept = default;

        bool init() noexcept override;

    private:
        // Do not change the macro! It's the soa callbacks declare.
        SOA_CALLBACK_DECLARE_FOR_MOTION_VELOCITY_SMOOTHER()
        std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> current_pose_ptr_;  // current vehicle pose
        std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> current_odometry_ptr_; // current odometry
        std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::VelocityLimit> external_velocity_limit_ptr_{
            nullptr};                                  // external velocity limit message
        std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> base_traj_raw_ptr_; // current base_waypoints

        double max_velocity_with_deceleration_;        // maximum velocity with deceleration
                                                       // for external velocity limit

        TrajectoryPoints prev_output_; // previously published trajectory

        // previous trajectory point closest to ego vehicle
        boost::optional<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint> prev_closest_point_{};
        boost::optional<AC_ROS::autoware_auto_planning_msgs::msg::TrajectoryPoint> current_closest_point_from_prev_output_{};

        bool is_reverse_;

        enum class AlgorithmType
        {
            INVALID = 0,
            JERK_FILTERED = 1,
            L2 = 2,
            LINF = 3,
            ANALYTICAL = 4,
        };

        enum class InitializeType
        {
            INIT = 0,
            LARGE_DEVIATION_REPLAN = 1,
            ENGAGING = 2,
            NORMAL = 3,
        };

        

        struct Param
        {
            double max_velocity = 0.0;                             // max velocity [m/s]
            double margin_to_insert_external_velocity_limit = 0.0; // for external velocity limit [m]
            double replan_vel_deviation = 0.0;                     // if speed error exceeds this [m/s],
                                                             // replan from current velocity
            double engage_velocity = 0.0;                          // use this speed when start moving [m/s]
            double engage_acceleration = 0.0;                      // use this acceleration when start moving [m/ss]
            double engage_exit_ratio = 0.0;                        // exit engage sequence
                                                             // when the speed exceeds ratio x engage_vel.
            double stopping_velocity = 0.0;                        // change target velocity to this value before v=0 point.
            double stopping_distance = 0.0;                        // distance for the stopping_velocity
            double extract_ahead_dist = 0.0;                       // forward waypoints distance from current position [m]
            double extract_behind_dist = 0.0;                      // backward waypoints distance from current position [m]
            double stop_dist_to_prohibit_engage = 0.0;             // prevent to move toward close stop point
            double ego_nearest_dist_threshold = 0.0;               // for ego's closest index calculation
            double ego_nearest_yaw_threshold = 0.0;                // for ego's closest index calculation

            resampling::PostResampleParamCS post_resample_param;
            std::string algorithm_type = "JerkFiltered"; // Option : JerkFiltered, Linf, L2
        } node_param_{};

        struct ExternalVelocityLimit
        {
            double velocity{0.0}; // current external_velocity_limit
            double dist{0.0};     // distance to set external velocity limit
        };
        ExternalVelocityLimit
            external_velocity_limit_; // velocity and distance constraint  of external velocity limit

        std::shared_ptr<SmootherBase> smoother_;

        bool publish_debug_trajs_; // publish planned trajectories

        double over_stop_velocity_warn_thr_ = 0.0; // threshold to publish over velocity warn
        double turning_curve_ = 0.025; // turning curve

        void calcExternalVelocityLimit();

        // publish methods
        void publishTrajectory(const TrajectoryPoints &traj);

        void publishStopDistance(const TrajectoryPoints &trajectory);

        // non-const methods
        void publishClosestState(const TrajectoryPoints &trajectory);

        void updatePrevValues(const TrajectoryPoints &final_result);

        // const methods
        bool checkData() const;

        void updateDataForExternalVelocityLimit();

        AlgorithmType getAlgorithmType(const std::string &algorithm_name) const;

        TrajectoryPoints calcTrajectoryVelocity(const TrajectoryPoints &traj_input);

        bool smoothVelocity(
            const TrajectoryPoints &input, const size_t input_closest,
            TrajectoryPoints &traj_smoothed);

        std::pair<Motion, InitializeType> calcInitialMotion(
            const TrajectoryPoints &input_traj, const size_t input_closest);

        void applyExternalVelocityLimit(TrajectoryPoints &traj);

        void insertBehindVelocity(
            const size_t output_closest, const InitializeType type, TrajectoryPoints &output);

        void applyStopApproachingVelocity(TrajectoryPoints &traj);

        void overwriteStopPoint(const TrajectoryPoints &input, TrajectoryPoints &output);

        double calcTravelDistance();

        bool isEngageStatus(const double target_vel);

        void publishDebugTrajectories(const std::vector<TrajectoryPoints> &debug_trajectories);

        void publishClosestVelocity(
            const TrajectoryPoints &trajectory, const AC_ROS::geometry_msgs::msg::Pose &current_pose,
            comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider>& pub);

        AC_ROS::autoware_auto_planning_msgs::msg::Trajectory toTrajectoryMsg(
            const TrajectoryPoints &points, const AC_ROS::std_msgs::msg::Header *header = nullptr) const;

        // debug
        tier4_autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch_;
        std::shared_ptr<AC_ROS::builtin_interfaces::msg::Time> prev_time_;
        double prev_acc_;

        // helper functions
        size_t findNearestIndexFromEgo(const TrajectoryPoints &points);
        bool isReverse(const TrajectoryPoints &points) const;
        void flipVelocity(TrajectoryPoints &points) const;
        void publishStopWatchTime();
        
        //
        size_t extractStopTrajectory(const TrajectoryPoints & traj, TrajectoryPoints & traj_extracted) const;
    };

}