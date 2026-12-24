#include "motion_velocity_smoother/motion_velocity_smoother.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"

#include "time_utils/time_utils.h"

namespace motion_velocity_smoother
{

Motion_velocity_smoother::Motion_velocity_smoother(
    acfw::rte::exec::Runnable::RunnableId runnableId,
    std::string runnableConfig)
    : Motion_velocity_smootherBase(runnableId, runnableConfig)
{
    acfw::cs::client::CSClient& paramClient
        = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result
        = paramClient.start("conf/user_parameters.json");

    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Motion_velocity_smoother constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Motion_velocity_smoother constructor, cs is already");
    }
    else
    {
        WarnLog("Motion_velocity_smoother constructor, cs init fail : %d",
            (int)result);
    }
}

// Initialize the runnable instance when it starts
bool Motion_velocity_smoother::init() noexcept
{
    auto ret = Motion_velocity_smootherBase::init();
    if (!ret)
    {
        ErrorLog("Motion_velocity_smoother runnable init failure !");
        return false;
    }

    // create smoother
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "algorithm_type"});
    node_param_.algorithm_type = static_cast<acfw::cs::client::String>(csValue);
    switch (getAlgorithmType(node_param_.algorithm_type))
    {
        case AlgorithmType::JERK_FILTERED:
        {
            smoother_ = std::make_shared<JerkFilteredSmoother>();
            break;
        }
        case AlgorithmType::L2:
        {
            smoother_ = std::make_shared<L2PseudoJerkSmoother>();
            break;
        }
        case AlgorithmType::LINF:
        {
            smoother_ = std::make_shared<LinfPseudoJerkSmoother>();
            break;
        }
        case AlgorithmType::ANALYTICAL:
        {
            smoother_ = std::make_shared<AnalyticalJerkConstrainedSmoother>();
            break;
        }
        default:
            throw std::domain_error(
                "[MotionVelocitySmootherNode] invalid algorithm");
    }

    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "max_velocity"});
    node_param_.max_velocity          = csValue;
    external_velocity_limit_.velocity = node_param_.max_velocity;
    max_velocity_with_deceleration_   = node_param_.max_velocity;

    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "publish_debug_trajs"});
    publish_debug_trajs_ = csValue;

    return true;
}

void Motion_velocity_smoother::onCurrentOdometryEvent(const core::ContextInfo&,
    const ACRT::nav_msgs::msg::Odometry* event)
{
    if (!current_odometry_ptr_)
    {
        current_odometry_ptr_
            = std::make_shared<AC_ROS::nav_msgs::msg::Odometry>();
    }
    current_odometry_ptr_->header         = event->header;
    current_odometry_ptr_->child_frame_id = event->child_frame_id;
    current_odometry_ptr_->pose           = event->pose;
    current_odometry_ptr_->twist          = event->twist;

    if (!current_pose_ptr_)
    {
        current_pose_ptr_
            = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
        // publish default max velocity
        ACRT::tier4_planning_msgs::msg::VelocityLimit max_vel_msg{};
        max_vel_msg.stamp = migration_utils::getTimeStampNow();
        acfw::cs::client::CSValue csValue
            = acfw::cs::client::CSClient::instance().get(
                {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "max_velocity"});
        node_param_.max_velocity = csValue;
        max_vel_msg.max_velocity = node_param_.max_velocity;
        m_velocity_limitProvider.sendEvent(&max_vel_msg);
    }
    current_pose_ptr_->header = event->header;
    current_pose_ptr_->pose   = event->pose.pose;
}

void Motion_velocity_smoother::onExternalVelocityLimitEvent(
    const core::ContextInfo&,
    const ACRT::tier4_planning_msgs::msg::VelocityLimit* event)
{
    if (!external_velocity_limit_ptr_)
    {
        external_velocity_limit_ptr_ = std::make_shared<
            AC_ROS::tier4_planning_msgs::msg::VelocityLimit>();
    }
    external_velocity_limit_ptr_->stamp           = event->stamp;
    external_velocity_limit_ptr_->max_velocity    = event->max_velocity;
    external_velocity_limit_ptr_->use_constraints = event->use_constraints;
    external_velocity_limit_ptr_->constraints     = event->constraints;
    external_velocity_limit_ptr_->sender          = event->sender;
}

template <typename T>
std::vector<double> calcCurvature(const T& points,
    const size_t num_sampling_points)
{
    std::vector<double> res(points.size());
    const size_t num_points = static_cast<int>(points.size());

    /* calculate curvature by circle fitting from three points */
    AC_ROS::geometry_msgs::msg::Point p1, p2, p3;
    size_t max_smoothing_num
        = static_cast<size_t>(std::floor(0.5 * (num_points - 1)));
    size_t L = std::min(num_sampling_points, max_smoothing_num);
    for (size_t i = L; i < num_points - L; ++i)
    {
        p1         = tier4_autoware_utils::getPoint(points.at(i - L));
        p2         = tier4_autoware_utils::getPoint(points.at(i));
        p3         = tier4_autoware_utils::getPoint(points.at(i + L));
        double den = std::max(tier4_autoware_utils::calcDistance2d(p1, p2)
                * tier4_autoware_utils::calcDistance2d(p2, p3)
                * tier4_autoware_utils::calcDistance2d(p3, p1),
            0.0001);
        const double curvature = 2.0
            * ((p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x))
            / den;
        res.at(i) = curvature;
    }

    /* first and last curvature is copied from next value */
    for (size_t i = 0; i < std::min(L, num_points); ++i)
    {
        res.at(i)                  = res.at(std::min(L, num_points - 1));
        res.at(num_points - 1 - i) = res.at(std::max(
            static_cast<int>(num_points) - static_cast<int>(L) - 1, 0));
    }
    return res;
}

void Motion_velocity_smoother::onCurrentTrajectoryEvent(
    const core::ContextInfo&,
    const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    DebugLog("========================= run start =========================");
    stop_watch_.tic();

    if (!base_traj_raw_ptr_)
    {
        base_traj_raw_ptr_ = std::make_shared<
            AC_ROS::autoware_auto_planning_msgs::msg::Trajectory>();
    }
    base_traj_raw_ptr_->header = event->header;
    base_traj_raw_ptr_->points = event->points;

    // guard
    if (!checkData())
    {
        return;
    }

    // calculate prev closest point
    if (!prev_output_.empty())
    {
        acfw::cs::client::CSValue csValue
            = acfw::cs::client::CSClient::instance().get(
                {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                    "ego_nearest_dist_threshold"});
        node_param_.ego_nearest_dist_threshold = csValue;
        csValue = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_yaw_threshold"});
        node_param_.ego_nearest_yaw_threshold = csValue;
        const size_t current_seg_idx
            = motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
                prev_output_,
                current_pose_ptr_->pose,
                node_param_.ego_nearest_dist_threshold,
                node_param_.ego_nearest_yaw_threshold);
        const auto closest_point
            = trajectory_utils::calcInterpolatedTrajectoryPoint(
                prev_output_, current_pose_ptr_->pose, current_seg_idx);
        current_closest_point_from_prev_output_ = closest_point;
    }

    // calculate distance to insert external velocity limit
    calcExternalVelocityLimit();
    updateDataForExternalVelocityLimit();

    // ignore current external velocity limit next time
    external_velocity_limit_ptr_ = nullptr;

    // calculate trajectory velocity
    auto input_points
        = motion_utils::convertToTrajectoryPointArray(*base_traj_raw_ptr_);

    // For negative velocity handling, multiple -1 to velocity if it is for
    // reverse. NOTE: this process must be in the beginning of the process
    is_reverse_ = isReverse(input_points);
    if (is_reverse_)
    {
        flipVelocity(input_points);
    }

    const auto output = calcTrajectoryVelocity(input_points);
    if (output.empty())
    {
        WarnLog("Output Point is empty");
        return;
    }

    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;

    // Note that output velocity is resampled by linear interpolation
    auto output_resampled1 = resampling::resampleTrajectory(
        output, current_odometry_ptr_->twist.twist.linear.x, current_pose_ptr_->pose,
        node_param_.ego_nearest_dist_threshold, node_param_.ego_nearest_yaw_threshold,
        node_param_.post_resample_param.toResampleParam(), false);

    // 在这里修改为定 里程 采样
    double nominal_ds = 0.02;
    auto output_resampled = resampling::resampleTrajectory(
        output_resampled1, current_pose_ptr_->pose,
        node_param_.ego_nearest_dist_threshold,
        node_param_.ego_nearest_yaw_threshold,
        node_param_.post_resample_param.toResampleParam(),
        nominal_ds,
        true);
    // 重新计算曲率
    auto curvatures     = calcCurvature(output_resampled, 150);
    auto turn_indicator = 0;
    csValue             = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "turning_curve"});
    turning_curve_ = csValue;
    for (size_t i = 0; i < output_resampled.size(); ++i)
    {
        output_resampled[i].rear_wheel_angle_rad = curvatures[i];
        if (turn_indicator != 0)
            continue;
        if (curvatures[i] > turning_curve_)
        {
            if (is_reverse_)
            {
                turn_indicator = 2;
            }
            else
            {
                turn_indicator = 1;
            }
        }
        else if (curvatures[i] < -turning_curve_)
        {
            if (is_reverse_)
            {
                turn_indicator = 1;
            }
            else
            {
                turn_indicator = 2;
            }
        }
    }
    ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand turn_signal;
    if (turn_indicator == 1)
    {
        turn_signal.command = AC_ROS::autoware_auto_vehicle_msgs::msg::
            TurnIndicatorsCommand_Constants::ENABLE_LEFT;
    }
    else if (turn_indicator == 2)
    {
        turn_signal.command = AC_ROS::autoware_auto_vehicle_msgs::msg::
            TurnIndicatorsCommand_Constants::ENABLE_RIGHT;
    }
    else
    {
        turn_signal.command = AC_ROS::autoware_auto_vehicle_msgs::msg::
            TurnIndicatorsCommand_Constants::DISABLE;
    }
    turn_signal.stamp = migration_utils::getTimeStampNow();
    m_turn_signal_pubProvider.sendEvent(&turn_signal);

    // Set 0 at the end of the trajectory
    if (!output_resampled.empty())
    {
        output_resampled.back().longitudinal_velocity_mps = 0.0;
    }

    // update previous step infomation
    updatePrevValues(output);

    // for reverse velocity
    // NOTE: this process must be in the end of the process
    if (is_reverse_)
    {
        flipVelocity(output_resampled);
    }

    // publish message
    publishTrajectory(output_resampled);

    // publish debug message
    publishStopDistance(output);
    publishClosestState(output);

    // Publish Calculation Time
    publishStopWatchTime();
    DebugLog(
        "========================== run() end ==========================\n\n");
}

void Motion_velocity_smoother::publishTrajectory(
    const TrajectoryPoints& trajectory)
{
    AC_ROS::autoware_auto_planning_msgs::msg::Trajectory publishing_trajectory
        = motion_utils::convertToTrajectory(trajectory);
    publishing_trajectory.header = base_traj_raw_ptr_->header;
    ACRT::autoware_auto_planning_msgs::msg::Trajectory
        publishing_trajectory_msg;
    publishing_trajectory_msg.header = publishing_trajectory.header;
    publishing_trajectory_msg.points = publishing_trajectory.points;
    m_trajectoryProvider.sendEvent(&publishing_trajectory_msg);

    const double lat_dist = std::fabs(motion_utils::calcLateralOffset(
        publishing_trajectory.points, current_pose_ptr_->pose.position));
    ACRT::tier4_debug_msgs::msg::Float32Stamped laterr_data;
    laterr_data.stamp = migration_utils::getTimeStampNow();
    laterr_data.data = static_cast<float>(lat_dist);
    m_laterr_pubProvider.sendEvent(&laterr_data);
}

void Motion_velocity_smoother::calcExternalVelocityLimit()
{
    if (!external_velocity_limit_ptr_)
    {
        return;
    }

    // on the first time, apply directly
    if (prev_output_.empty() || !current_closest_point_from_prev_output_)
    {
        external_velocity_limit_.velocity
            = external_velocity_limit_ptr_->max_velocity;
        ACRT::tier4_planning_msgs::msg::VelocityLimit velocity_limit_msg;
        velocity_limit_msg.stamp = external_velocity_limit_ptr_->stamp;
        velocity_limit_msg.max_velocity
            = external_velocity_limit_ptr_->max_velocity;
        velocity_limit_msg.use_constraints
            = external_velocity_limit_ptr_->use_constraints;
        velocity_limit_msg.constraints
            = external_velocity_limit_ptr_->constraints;
        velocity_limit_msg.sender = external_velocity_limit_ptr_->sender;
        m_velocity_limitProvider.sendEvent(&velocity_limit_msg);
        return;
    }

    constexpr double eps = 1.0E-04;
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "margin_to_insert_external_velocity_limit"});
    node_param_.margin_to_insert_external_velocity_limit = csValue;
    const double margin = node_param_.margin_to_insert_external_velocity_limit;

    // calculate distance and maximum velocity
    // to decelerate to external velocity limit with jerk and acceleration
    // constraints.
    // if external velocity limit decreases
    if (std::fabs((external_velocity_limit_.velocity
            - external_velocity_limit_ptr_->max_velocity))
        > eps)
    {
        const double v0 = current_closest_point_from_prev_output_
                              ->longitudinal_velocity_mps;
        const double a0
            = current_closest_point_from_prev_output_->acceleration_mps2;

        if (isEngageStatus(v0))
        {
            max_velocity_with_deceleration_
                = external_velocity_limit_ptr_->max_velocity;
            external_velocity_limit_.dist = 0.0;
        }
        else
        {
            const auto& cstr = external_velocity_limit_ptr_->constraints;
            const auto a_min = external_velocity_limit_ptr_->use_constraints
                ? cstr.min_acceleration
                : smoother_->getMinDecel();
            const auto j_max = external_velocity_limit_ptr_->use_constraints
                ? cstr.max_jerk
                : smoother_->getMaxJerk();
            const auto j_min = external_velocity_limit_ptr_->use_constraints
                ? cstr.min_jerk
                : smoother_->getMinJerk();

            // If the closest acceleration is positive, velocity will increase
            // until the acceleration becomes zero
            // So we set the maximum increased velocity as the velocity limit
            if (a0 > 0)
            {
                max_velocity_with_deceleration_ = v0 - 0.5 * a0 * a0 / j_min;

                external_velocity_limit_.dist = 0.0;
            }
            else
            {
                max_velocity_with_deceleration_ = v0;
            }

            if (external_velocity_limit_ptr_->max_velocity
                < max_velocity_with_deceleration_)
            {
                // TODO(mkuri) If v0 <
                // external_velocity_limit_ptr_->max_velocity <
                // max_velocity_with_deceleration_ meets, stronger jerk than
                // expected may be applied to external velocity limit.
                if (v0 < external_velocity_limit_ptr_->max_velocity)
                {
                    DebugLog(
                        "Stronger jerk than expected may be applied to "
                        "external velocity limit in this condition.");
                }

                double stop_dist = 0.0;
                std::map<double, double> jerk_profile;
                if (!trajectory_utils::calcStopDistWithJerkConstraints(v0,
                        a0,
                        j_max,
                        j_min,
                        a_min,
                        external_velocity_limit_ptr_->max_velocity,
                        jerk_profile,
                        stop_dist))
                {
                    DebugLog("Stop distance calculation failed!");
                }
                external_velocity_limit_.dist = stop_dist + margin;
            }
            else
            {
                max_velocity_with_deceleration_
                    = external_velocity_limit_ptr_->max_velocity;
                external_velocity_limit_.dist = 0.0;
            }
        }
    }

    external_velocity_limit_.velocity
        = external_velocity_limit_ptr_->max_velocity;
    ACRT::tier4_planning_msgs::msg::VelocityLimit velocity_limit_msg;
    velocity_limit_msg.stamp = external_velocity_limit_ptr_->stamp;
    velocity_limit_msg.max_velocity
        = external_velocity_limit_ptr_->max_velocity;
    velocity_limit_msg.use_constraints
        = external_velocity_limit_ptr_->use_constraints;
    velocity_limit_msg.constraints = external_velocity_limit_ptr_->constraints;
    velocity_limit_msg.sender      = external_velocity_limit_ptr_->sender;
    m_velocity_limitProvider.sendEvent(&velocity_limit_msg);

    return;
}

bool Motion_velocity_smoother::checkData() const
{
    if (!current_pose_ptr_ || !current_odometry_ptr_ || !base_traj_raw_ptr_)
    {
        DebugLog(
            "wait topics : current_pose = %d, current_vel = %d, base_traj = %d",
            (bool)current_pose_ptr_,
            (bool)current_odometry_ptr_,
            (bool)base_traj_raw_ptr_);
        return false;
    }
    if (base_traj_raw_ptr_->points.size() < 2)
    {
        DebugLog("input trajectory size must > 1. Skip computation.");
        return false;
    }

    return true;
}

void Motion_velocity_smoother::updateDataForExternalVelocityLimit()
{
    if (prev_output_.empty())
    {
        return;
    }

    // calculate distance to insert external velocity limit
    const double travel_dist = calcTravelDistance();
    external_velocity_limit_.dist
        = std::max(external_velocity_limit_.dist - travel_dist, 0.0);
    DebugLog("run: travel_dist = %f, external_velocity_limit_dist_ = %f",
        travel_dist,
        external_velocity_limit_.dist);

    return;
}

TrajectoryPoints Motion_velocity_smoother::calcTrajectoryVelocity(
    const TrajectoryPoints& traj_input)
{
    TrajectoryPoints output{};  // velocity is optimized by qp solver

    // Extract trajectory around self-position with desired forward-backward
    // length
    const size_t input_closest = findNearestIndexFromEgo(traj_input);

    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "extract_ahead_dist"});
    node_param_.extract_ahead_dist = csValue;
    csValue                        = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "extract_behind_dist"});
    node_param_.extract_behind_dist = csValue;
    auto traj_extracted = trajectory_utils::extractPathAroundIndex(traj_input,
        input_closest,
        node_param_.extract_ahead_dist,
        node_param_.extract_behind_dist);
    if (traj_extracted.empty())
    {
        DebugLog("Fail to extract the path from the input trajectory");
        return prev_output_;
    }

    // Debug
    if (publish_debug_trajs_)
    {
        auto tmp = traj_extracted;
        if (is_reverse_)
            flipVelocity(tmp);
        AC_ROS::autoware_auto_planning_msgs::msg::Trajectory trajectory_raw
            = toTrajectoryMsg(tmp);
        ACRT::autoware_auto_planning_msgs::msg::Trajectory trajectory_raw_msg;
        trajectory_raw_msg.header = trajectory_raw.header;
        trajectory_raw_msg.points = trajectory_raw.points;
        m_trajectory_rawProvider.sendEvent(&trajectory_raw_msg);
    }

    // Apply external velocity limit
    applyExternalVelocityLimit(traj_extracted);

    // Apply velocity to approach stop point
    applyStopApproachingVelocity(traj_extracted);

    // Debug
    if (publish_debug_trajs_)
    {
        auto tmp = traj_extracted;
        if (is_reverse_)
            flipVelocity(tmp);
        AC_ROS::autoware_auto_planning_msgs::msg::Trajectory trajectory_vel_lim
            = toTrajectoryMsg(traj_extracted);
        ACRT::autoware_auto_planning_msgs::msg::Trajectory
            trajectory_vel_lim_msg;
        trajectory_vel_lim_msg.header = trajectory_vel_lim.header;
        trajectory_vel_lim_msg.points = trajectory_vel_lim.points;
        m_trajectory_vel_limProvider.sendEvent(&trajectory_vel_lim_msg);
    }

    size_t stop_idx = 0;
    TrajectoryPoints traj_extracted_tail;
    stop_idx = extractStopTrajectory(traj_extracted, traj_extracted_tail); // 去除轨迹尾部速度为0的点

    // Change trajectory velocity to zero when current_velocity == 0 & stop_dist is close
    const size_t traj_extracted_closest = findNearestIndexFromEgo(traj_extracted_tail);

    // Smoothing velocity
    if (!smoothVelocity(traj_extracted_tail, traj_extracted_closest, output))
    {
        return prev_output_;
    }

    // 添加轨迹尾部速度为0的点
    if((stop_idx != 0) && (stop_idx < traj_extracted.size())){
        // std::cout << "stop_idx: " << stop_idx << "size: " << traj_extracted.size()
        // << "out: " << output.size() << std::endl;
        output.insert(output.end(), traj_extracted.begin() + stop_idx, traj_extracted.end());
    }
    return output;
}

bool Motion_velocity_smoother::smoothVelocity(const TrajectoryPoints& input,
    const size_t input_closest,
    TrajectoryPoints& traj_smoothed)
{
    // Calculate initial motion for smoothing
    const auto [initial_motion, type] = calcInitialMotion(input, input_closest);

    // Lateral acceleration limit
    const auto traj_lateral_acc_filtered
        = smoother_->applyLateralAccelerationFilter(
            input, initial_motion.vel, initial_motion.acc, true);
    if (!traj_lateral_acc_filtered)
    {
        DebugLog("Fail to do traj_lateral_acc_filtered");

        return false;
    }

    // Steering angle rate limit 停车点跳变 临时屏蔽

    // auto traj_steering_rate_limited
    //     = smoother_->applySteeringRateLimit(*traj_lateral_acc_filtered);
    // if (!traj_steering_rate_limited)
    // {
    //     ErrorLog("Fail to do traj_steering_rate_limited");
    //     return false;
    // }

    // int idxmm = findNearestIndexFromEgo(*traj_steering_rate_limited);
    // int idxmm2 = findNearestIndexFromEgo(*traj_lateral_acc_filtered);
    // std::cout<<"cur_vel_acc"<<traj_lateral_acc_filtered->at(idxmm2).longitudinal_velocity_mps <<std::endl;
    // std::cout<<"cur_vel_steerc"<<traj_steering_rate_limited->at(idxmm).longitudinal_velocity_mps <<std::endl;
    // if(current_odometry_ptr_->twist.twist.linear.x < 5.0/3.6)
    // {//daism add freespace low speed 3.6km/h
    //   traj_steering_rate_limited = boost::optional<TrajectoryPoints>(input);
    // }

    // Resample trajectory with ego-velocity based interval distance
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    auto traj_resampled
        = smoother_->resampleTrajectory(*traj_lateral_acc_filtered,
            current_odometry_ptr_->twist.twist.linear.x,
            current_pose_ptr_->pose,
            node_param_.ego_nearest_dist_threshold,
            node_param_.ego_nearest_yaw_threshold);

    const size_t traj_resampled_closest
        = findNearestIndexFromEgo(traj_resampled);

    // Set 0[m/s] in the terminal point
    if (!traj_resampled.empty())
    {
        traj_resampled.back().longitudinal_velocity_mps = 0.0;
    }

    // Publish Closest Resample Trajectory Velocity
    publishClosestVelocity(traj_resampled,
        current_pose_ptr_->pose,
        m_debug_closest_max_velocityProvider);

    // Clip trajectory from closest point
    TrajectoryPoints clipped;
    clipped.insert(clipped.end(),
        traj_resampled.begin() + traj_resampled_closest,
        traj_resampled.end());

    std::vector<TrajectoryPoints> debug_trajectories;
    if (!smoother_->apply(initial_motion.vel,
            initial_motion.acc,
            clipped,
            traj_smoothed,
            debug_trajectories))
    {
        WarnLog("Fail to solve optimization.");
    }

    // Set 0 velocity after input-stop-point
    overwriteStopPoint(clipped, traj_smoothed);

    traj_smoothed.insert(traj_smoothed.begin(),
        traj_resampled.begin(),
        traj_resampled.begin() + traj_resampled_closest);

    // For the endpoint of the trajectory
    if (!traj_smoothed.empty())
    {
        traj_smoothed.back().longitudinal_velocity_mps = 0.0;
    }

    // Max velocity filter for safety
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "max_velocity"});
    node_param_.max_velocity = csValue;
    trajectory_utils::applyMaximumVelocityLimit(traj_resampled_closest,
        traj_smoothed.size(),
        node_param_.max_velocity,
        traj_smoothed);

    // Insert behind velocity for output's consistency
    insertBehindVelocity(traj_resampled_closest, type, traj_smoothed);

    DebugLog(
        "smoothVelocity : traj_smoothed.size() = %lu", traj_smoothed.size());
    if (publish_debug_trajs_)
    {
        {
            auto tmp = *traj_lateral_acc_filtered;
            if (is_reverse_)
                flipVelocity(tmp);
            AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
                trajectory_latacc_filtered
                = toTrajectoryMsg(tmp);
            ACRT::autoware_auto_planning_msgs::msg::Trajectory
                trajectory_latacc_filtered_msg;
            trajectory_latacc_filtered_msg.header
                = trajectory_latacc_filtered.header;
            trajectory_latacc_filtered_msg.points
                = trajectory_latacc_filtered.points;
            m_trajectory_latacc_filteredProvider.sendEvent(
                &trajectory_latacc_filtered_msg);
        }
        {
            auto tmp = traj_resampled;
            if (is_reverse_)
                flipVelocity(tmp);
            AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
                trajectory_resampled
                = toTrajectoryMsg(tmp);
            ACRT::autoware_auto_planning_msgs::msg::Trajectory
                trajectory_resampled_msg;
            trajectory_resampled_msg.header = trajectory_resampled.header;
            trajectory_resampled_msg.points = trajectory_resampled.points;
            m_trajectory_resampledProvider.sendEvent(&trajectory_resampled_msg);
        }
        {
            // auto tmp = *traj_steering_rate_limited;
            // if (is_reverse_)
            //     flipVelocity(tmp);
            // AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
            //     trajectory_steering_rate_limited
            //     = toTrajectoryMsg(tmp);
            // ACRT::autoware_auto_planning_msgs::msg::Trajectory
            //     trajectory_steering_rate_limited_msg;
            // trajectory_steering_rate_limited_msg.header
            //     = trajectory_steering_rate_limited.header;
            // trajectory_steering_rate_limited_msg.points
            //     = trajectory_steering_rate_limited.points;
            // m_trajectory_steering_rate_limitedProvider.sendEvent(
            //     &trajectory_steering_rate_limited_msg);
        }

        if (!debug_trajectories.empty())
        {
            for (auto& debug_trajectory : debug_trajectories)
            {
                debug_trajectory.insert(debug_trajectory.begin(),
                    traj_resampled.begin(),
                    traj_resampled.begin() + traj_resampled_closest);
                for (size_t i = 0; i < traj_resampled_closest; ++i)
                {
                    debug_trajectory.at(i).longitudinal_velocity_mps
                        = debug_trajectory.at(traj_resampled_closest)
                              .longitudinal_velocity_mps;
                }
            }
        }
        publishDebugTrajectories(debug_trajectories);
    }

    return true;
}

void Motion_velocity_smoother::insertBehindVelocity(const size_t output_closest,
    const InitializeType type,
    TrajectoryPoints& output) 
{
    const bool keep_closest_vel_for_behind = (type == InitializeType::INIT
        || type == InitializeType::LARGE_DEVIATION_REPLAN
        || type == InitializeType::ENGAGING);

    for (size_t i = output_closest - 1; i < output.size(); --i)
    {
        if (keep_closest_vel_for_behind)
        {
            output.at(i).longitudinal_velocity_mps
                = output.at(output_closest).longitudinal_velocity_mps;
            output.at(i).acceleration_mps2
                = output.at(output_closest).acceleration_mps2;
        }
        else
        {
            // TODO(planning/control team) deal with overlapped lanes with the
            // same direction
            const size_t seg_idx = [&]() {
                // with distance and yaw thresholds
                acfw::cs::client::CSValue csValue
                    = acfw::cs::client::CSClient::instance().get(
                        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                            "ego_nearest_dist_threshold"});
                node_param_.ego_nearest_dist_threshold = csValue;
                csValue = acfw::cs::client::CSClient::instance().get(
                    {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                        "ego_nearest_yaw_threshold"});
                node_param_.ego_nearest_yaw_threshold = csValue;
                const auto opt_nearest_seg_idx
                    = motion_utils::findNearestSegmentIndex(prev_output_,
                        output.at(i).pose,
                        node_param_.ego_nearest_dist_threshold,
                        node_param_.ego_nearest_yaw_threshold);
                if (opt_nearest_seg_idx)
                {
                    return opt_nearest_seg_idx.get();
                }

                // with distance threshold
                const auto opt_second_nearest_seg_idx
                    = motion_utils::findNearestSegmentIndex(prev_output_,
                        output.at(i).pose,
                        node_param_.ego_nearest_dist_threshold);
                if (opt_second_nearest_seg_idx)
                {
                    return opt_second_nearest_seg_idx.get();
                }

                return motion_utils::findNearestSegmentIndex(
                    prev_output_, output.at(i).pose.position);
            }();
            const auto prev_output_point
                = trajectory_utils::calcInterpolatedTrajectoryPoint(
                    prev_output_, output.at(i).pose, seg_idx);

            // output should be always positive: TODO(Horibe) think better way
            output.at(i).longitudinal_velocity_mps
                = std::abs(prev_output_point.longitudinal_velocity_mps);
            output.at(i).acceleration_mps2
                = prev_output_point.acceleration_mps2;
        }
    }
}

void Motion_velocity_smoother::publishStopDistance(
    const TrajectoryPoints& trajectory)
{
    const size_t closest = findNearestIndexFromEgo(trajectory);

    // stop distance calculation
    const double stop_dist_lim{50.0};
    double stop_dist{stop_dist_lim};
    const auto stop_idx{motion_utils::searchZeroVelocityIndex(trajectory)};
    if (stop_idx)
    {
        stop_dist
            = motion_utils::calcSignedArcLength(trajectory, closest, *stop_idx);
    }
    else
    {
        stop_dist = closest > 0 ? stop_dist : -stop_dist;
    }
    ACRT::tier4_debug_msgs::msg::Float32Stamped dist_to_stopline{};
    dist_to_stopline.stamp = migration_utils::getTimeStampNow();
    dist_to_stopline.data
        = std::clamp(stop_dist, -stop_dist_lim, stop_dist_lim);
    m_dist_to_stoplineProvider.sendEvent(&dist_to_stopline);
}

std::pair<Motion, Motion_velocity_smoother::InitializeType>
Motion_velocity_smoother::calcInitialMotion(const TrajectoryPoints& input_traj,
    const size_t input_closest)
{
    const double vehicle_speed{
        std::fabs(current_odometry_ptr_->twist.twist.linear.x)};
    const double target_vel{
        std::fabs(input_traj.at(input_closest).longitudinal_velocity_mps)};

    Motion initial_motion;
    InitializeType type{};

    // first time
    if (!current_closest_point_from_prev_output_)
    {
        initial_motion.vel = vehicle_speed;
        initial_motion.acc = 0.0;
        type               = InitializeType::INIT;
        return std::make_pair(initial_motion, type);
    }

    // when velocity tracking deviation is large
    const double desired_vel{
        current_closest_point_from_prev_output_->longitudinal_velocity_mps};
    const double vel_error{vehicle_speed - std::fabs(desired_vel)};
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "replan_vel_deviation"});
    node_param_.replan_vel_deviation = csValue;
    if (std::fabs(vel_error) > node_param_.replan_vel_deviation)
    {
        type               = InitializeType::LARGE_DEVIATION_REPLAN;
        initial_motion.vel = vehicle_speed;  // use current vehicle speed
        initial_motion.acc
            = current_closest_point_from_prev_output_->acceleration_mps2;
        DebugLog(
            "calcInitialMotion : Large deviation error for speed control. Use "
            "current speed for "
            "initial value, desired_vel = %f, vehicle_speed = %f, vel_error = "
            "%f, error_thr = %f",
            desired_vel,
            vehicle_speed,
            vel_error,
            node_param_.replan_vel_deviation);
        return std::make_pair(initial_motion, type);
    }

    // if current vehicle velocity is low && base_desired speed is high,
    // use engage_velocity for engage vehicle
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "engage_velocity"});
    node_param_.engage_velocity = csValue;
    csValue                     = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "engage_exit_ratio"});
    node_param_.engage_exit_ratio = csValue;
    const double engage_vel_thr   = node_param_.engage_velocity
        * std::min(std::max(node_param_.engage_exit_ratio, 0.0), 1.0);
    if (vehicle_speed < engage_vel_thr)
    {
        if (target_vel >= node_param_.engage_velocity)
        {
            const auto idx = motion_utils::searchZeroVelocityIndex(input_traj);
            const double stop_dist = idx
                ? tier4_autoware_utils::calcDistance2d(
                      input_traj.at(*idx), input_traj.at(input_closest))
                : 0.0;
            acfw::cs::client::CSValue csValue
                = acfw::cs::client::CSClient::instance().get(
                    {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                        "stop_dist_to_prohibit_engage"});
            node_param_.stop_dist_to_prohibit_engage = csValue;
            csValue = acfw::cs::client::CSClient::instance().get(
                {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                    "engage_acceleration"});
            node_param_.engage_acceleration = csValue;
            if (!idx || stop_dist > node_param_.stop_dist_to_prohibit_engage)
            {
                type               = InitializeType::ENGAGING;
                initial_motion.vel = node_param_.engage_velocity;
                initial_motion.acc = node_param_.engage_acceleration;
                DebugLog(
                    "calcInitialMotion : vehicle speed is low (%.3f), and "
                    "desired speed is high (%.3f). Use "
                    "engage speed (%.3f) until vehicle speed reaches "
                    "engage_vel_thr (%.3f). stop_dist = %.3f",
                    vehicle_speed,
                    target_vel,
                    node_param_.engage_velocity,
                    engage_vel_thr,
                    stop_dist);
                return std::make_pair(initial_motion, type);
            }
            else
            {
                DebugLog(
                    "calcInitialMotion : stop point is close (%.3f[m]). no "
                    "engage.",
                    stop_dist);
            }
        }
        else if (target_vel > 0.0)
        {
            WarnLog(
                "calcInitialMotion : target velocity(%.3f[m/s]) is lower than "
                "engage velocity(%.3f[m/s]). ",
                target_vel,
                node_param_.engage_velocity);
        }
    }

    // normal update: use closest in current_closest_point_from_prev_output
    type = InitializeType::NORMAL;
    initial_motion.vel
        = current_closest_point_from_prev_output_->longitudinal_velocity_mps;
    initial_motion.acc
        = current_closest_point_from_prev_output_->acceleration_mps2;
    DebugLog(
        "calcInitialMotion : normal update. v0 = %f, a0 = %f, vehicle_speed = "
        "%f, target_vel = %f",
        initial_motion.vel,
        initial_motion.acc,
        vehicle_speed,
        target_vel);
    return std::make_pair(initial_motion, type);
}

void Motion_velocity_smoother::overwriteStopPoint(const TrajectoryPoints& input,
    TrajectoryPoints& output)
{
    const auto stop_idx = motion_utils::searchZeroVelocityIndex(input);
    if (!stop_idx)
    {
        return;
    }

    // Get Closest Point from Output
    // TODO(planning/control team) deal with overlapped lanes with the same
    // directions
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    const auto nearest_output_point_idx = motion_utils::findNearestIndex(output,
        input.at(*stop_idx).pose,
        node_param_.ego_nearest_dist_threshold,
        node_param_.ego_nearest_yaw_threshold);

    // check over velocity
    bool is_stop_velocity_exceeded{false};
    double input_stop_vel{};
    double output_stop_vel{};
    if (nearest_output_point_idx)
    {
        double optimized_stop_point_vel
            = output.at(*nearest_output_point_idx).longitudinal_velocity_mps;
        acfw::cs::client::CSValue csValue
            = acfw::cs::client::CSClient::instance().get(
                {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                    "over_stop_velocity_warn_thr"});
        over_stop_velocity_warn_thr_ = csValue;
        is_stop_velocity_exceeded
            = (optimized_stop_point_vel > over_stop_velocity_warn_thr_);
        input_stop_vel = input.at(*stop_idx).longitudinal_velocity_mps;
        output_stop_vel
            = output.at(*nearest_output_point_idx).longitudinal_velocity_mps;
        trajectory_utils::applyMaximumVelocityLimit(
            *nearest_output_point_idx, output.size(), 0.0, output);
        DebugLog(
            "replan : input_stop_idx = %lu, stop velocity : input = %f, output "
            "= %f, thr = %f",
            *nearest_output_point_idx,
            input_stop_vel,
            output_stop_vel,
            over_stop_velocity_warn_thr_);
    }
    else
    {
        input_stop_vel  = -1.0;
        output_stop_vel = -1.0;
        DebugLog(
            "replan : input_stop_idx = -1, stop velocity : input = %f, output "
            "= %f, thr = %f",
            input_stop_vel,
            output_stop_vel,
            over_stop_velocity_warn_thr_);
    }

    {
        ACRT::tier4_planning_msgs::msg::StopSpeedExceeded msg{};
        msg.stamp               = migration_utils::getTimeStampNow();
        msg.stop_speed_exceeded = is_stop_velocity_exceeded;
        m_over_stop_velocityProvider.sendEvent(&msg);
    }
}

void Motion_velocity_smoother::applyExternalVelocityLimit(
    TrajectoryPoints& traj)
{
    if (traj.size() < 1)
    {
        return;
    }

    trajectory_utils::applyMaximumVelocityLimit(
        0, traj.size(), max_velocity_with_deceleration_, traj);

    trajectory_utils::applyMaximumVelocityLimit(//修改限速停车后自车继续行驶问题
        0, traj.size(), external_velocity_limit_.velocity, traj);

    // const size_t closest_idx = findNearestIndexFromEgo(traj);

    // double dist = 0.0;
    // for (size_t idx = closest_idx; idx < traj.size() - 1; ++idx)
    // {
    //     dist += tier4_autoware_utils::calcDistance2d(
    //         traj.at(idx), traj.at(idx + 1));
    //     if (dist > external_velocity_limit_.dist)
    //     {
    //         trajectory_utils::applyMaximumVelocityLimit(
    //             idx + 1, traj.size(), external_velocity_limit_.velocity, traj);
    //         return;
    //     }
    // }

    traj.back().longitudinal_velocity_mps
        = std::min(traj.back().longitudinal_velocity_mps,
            static_cast<float>(external_velocity_limit_.velocity));

    DebugLog("externalVelocityLimit : limit_vel = %.3f",
        external_velocity_limit_.velocity);
}

void Motion_velocity_smoother::applyStopApproachingVelocity(
    TrajectoryPoints& traj)
{
    const auto stop_idx = motion_utils::searchZeroVelocityIndex(traj);
    if (!stop_idx)
    {
        return;  // no stop point.
    }
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "stopping_distance"});
    node_param_.stopping_distance = csValue;
    csValue                       = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "stopping_velocity"});
    node_param_.stopping_velocity = csValue;
    double distance_sum           = 0.0;
    for (size_t i = *stop_idx - 1; i < traj.size(); --i)
    {  // search backward
        distance_sum
            += tier4_autoware_utils::calcDistance2d(traj.at(i), traj.at(i + 1));
        if (distance_sum > node_param_.stopping_distance)
        {
            break;
        }
        if (traj.at(i).longitudinal_velocity_mps
            > node_param_.stopping_velocity)
        {
            traj.at(i).longitudinal_velocity_mps
                = node_param_.stopping_velocity;
        }
    }
}

void Motion_velocity_smoother::publishDebugTrajectories(
    const std::vector<TrajectoryPoints>& debug_trajectories)
{
    auto debug_trajectories_tmp = debug_trajectories;
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "algorithm_type"});
    node_param_.algorithm_type = static_cast<acfw::cs::client::String>(csValue);
    if (getAlgorithmType(node_param_.algorithm_type)
        == AlgorithmType::JERK_FILTERED)
    {
        if (debug_trajectories_tmp.size() != 3)
        {
            DebugLog("Size of the debug trajectories is incorrect");
            return;
        }
        if (is_reverse_)
        {
            flipVelocity(debug_trajectories_tmp.at(0));
            flipVelocity(debug_trajectories_tmp.at(1));
            flipVelocity(debug_trajectories_tmp.at(2));
        }
        AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
            forward_filtered_trajectory
            = toTrajectoryMsg(debug_trajectories_tmp.at(0));
        ACRT::autoware_auto_planning_msgs::msg::Trajectory
            forward_filtered_trajectory_msg;
        forward_filtered_trajectory_msg.header
            = forward_filtered_trajectory.header;
        forward_filtered_trajectory_msg.points
            = forward_filtered_trajectory.points;
        m_forward_filtered_trajectoryProvider.sendEvent(
            &forward_filtered_trajectory_msg);

        AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
            backward_filtered_trajectory
            = toTrajectoryMsg(debug_trajectories_tmp.at(1));
        ACRT::autoware_auto_planning_msgs::msg::Trajectory
            backward_filtered_trajectory_msg;
        backward_filtered_trajectory_msg.header
            = backward_filtered_trajectory.header;
        backward_filtered_trajectory_msg.points
            = backward_filtered_trajectory.points;
        m_backward_filtered_trajectoryProvider.sendEvent(
            &backward_filtered_trajectory_msg);

        AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
            merged_filtered_trajectory
            = toTrajectoryMsg(debug_trajectories_tmp.at(2));
        ACRT::autoware_auto_planning_msgs::msg::Trajectory
            merged_filtered_trajectory_msg;
        merged_filtered_trajectory_msg.header
            = merged_filtered_trajectory.header;
        merged_filtered_trajectory_msg.points
            = merged_filtered_trajectory.points;
        m_merged_filtered_trajectoryProvider.sendEvent(
            &merged_filtered_trajectory_msg);
        publishClosestVelocity(debug_trajectories_tmp.at(2),
            current_pose_ptr_->pose,
            m_closest_merged_velocityProvider);
    }
}

void Motion_velocity_smoother::publishClosestVelocity(
    const TrajectoryPoints& trajectory,
    const AC_ROS::geometry_msgs::msg::Pose& current_pose,
    comm::SOAService<ACRT::tier4_debug_msgs::msg::Float32StampedProvider>& pub)
{
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    const size_t current_seg_idx
        = motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
            trajectory,
            current_pose,
            node_param_.ego_nearest_dist_threshold,
            node_param_.ego_nearest_yaw_threshold);
    const auto closest_point
        = trajectory_utils::calcInterpolatedTrajectoryPoint(
            trajectory, current_pose, current_seg_idx);

    ACRT::tier4_debug_msgs::msg::Float32Stamped vel_data{};
    vel_data.stamp = migration_utils::getTimeStampNow();
    vel_data.data  = std::max(
        closest_point.longitudinal_velocity_mps, static_cast<float>(0.0));
    pub.sendEvent(&vel_data);
}

void Motion_velocity_smoother::publishClosestState(
    const TrajectoryPoints& trajectory)
{
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    const size_t current_seg_idx
        = motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
            trajectory,
            current_pose_ptr_->pose,
            node_param_.ego_nearest_dist_threshold,
            node_param_.ego_nearest_yaw_threshold);
    const auto closest_point
        = trajectory_utils::calcInterpolatedTrajectoryPoint(
            trajectory, current_pose_ptr_->pose, current_seg_idx);

    auto publishFloat
        = [=](const double data,
              comm::SOAService<
                  ACRT::tier4_debug_msgs::msg::Float32StampedProvider>& pub) {
              ACRT::tier4_debug_msgs::msg::Float32Stamped msg{};
              msg.stamp = migration_utils::getTimeStampNow();
              msg.data  = data;
              pub.sendEvent(&msg);
              return;
          };

    const double curr_vel{closest_point.longitudinal_velocity_mps};
    const double curr_acc{closest_point.acceleration_mps2};
    if (!prev_time_)
    {
        prev_time_ = std::make_shared<AC_ROS::builtin_interfaces::msg::Time>(
            migration_utils::getTimeStampNow());
        prev_acc_ = curr_acc;
        return;
    }

    // Calculate jerk
    AC_ROS::builtin_interfaces::msg::Time curr_time{
        migration_utils::getTimeStampNow()};
    // double dt = (curr_time - *prev_time_).seconds();
    double dt        = curr_time.sec - prev_time_->sec;
    double curr_jerk = (curr_acc - prev_acc_) / dt;

    // Publish data
    publishFloat(curr_vel, m_debug_closest_velocityProvider);
    publishFloat(curr_acc, m_debug_closest_accProvider);
    publishFloat(curr_jerk, m_debug_closest_jerkProvider);

    // Update
    prev_acc_   = curr_acc;
    *prev_time_ = curr_time;
}

void Motion_velocity_smoother::updatePrevValues(
    const TrajectoryPoints& final_result)
{
    prev_output_ = final_result;
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    const size_t current_seg_idx
        = motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
            final_result,
            current_pose_ptr_->pose,
            node_param_.ego_nearest_dist_threshold,
            node_param_.ego_nearest_yaw_threshold);
    const auto closest_point
        = trajectory_utils::calcInterpolatedTrajectoryPoint(
            final_result, current_pose_ptr_->pose, current_seg_idx);
    prev_closest_point_ = closest_point;
}

Motion_velocity_smoother::AlgorithmType
Motion_velocity_smoother::getAlgorithmType(
    const std::string& algorithm_name) const
{
    if (algorithm_name == "JerkFiltered")
    {
        return AlgorithmType::JERK_FILTERED;
    }
    if (algorithm_name == "L2")
    {
        return AlgorithmType::L2;
    }
    if (algorithm_name == "Linf")
    {
        return AlgorithmType::LINF;
    }
    if (algorithm_name == "Analytical")
    {
        return AlgorithmType::ANALYTICAL;
    }

    throw std::domain_error(
        "[Motion_velocity_smoother] undesired algorithm is selected.");
    return AlgorithmType::INVALID;
}

double Motion_velocity_smoother::calcTravelDistance()
{
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    const size_t current_seg_idx
        = motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
            prev_output_,
            current_pose_ptr_->pose,
            node_param_.ego_nearest_dist_threshold,
            node_param_.ego_nearest_yaw_threshold);
    const auto closest_point
        = trajectory_utils::calcInterpolatedTrajectoryPoint(
            prev_output_, current_pose_ptr_->pose, current_seg_idx);

    if (prev_closest_point_)
    {
        const double travel_dist = tier4_autoware_utils::calcDistance2d(
            *prev_closest_point_, closest_point);
        return travel_dist;
    }

    return 0.0;
}

bool Motion_velocity_smoother::isEngageStatus(const double target_vel)
{
    const double vehicle_speed
        = std::fabs(current_odometry_ptr_->twist.twist.linear.x);
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "engage_velocity"});
    node_param_.engage_velocity = csValue;
    csValue                     = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE, "engage_exit_ratio"});
    node_param_.engage_exit_ratio = csValue;
    const double engage_vel_thr   = node_param_.engage_velocity
        * std::min(std::max(node_param_.engage_exit_ratio, 0.0), 1.0);
    return vehicle_speed < engage_vel_thr
        && target_vel >= node_param_.engage_velocity;
}

AC_ROS::autoware_auto_planning_msgs::msg::Trajectory
Motion_velocity_smoother::toTrajectoryMsg(const TrajectoryPoints& points,
    const AC_ROS::std_msgs::msg::Header* header) const
{
    auto trajectory   = motion_utils::convertToTrajectory(points);
    trajectory.header = header ? *header : base_traj_raw_ptr_->header;
    return trajectory;
}

size_t Motion_velocity_smoother::findNearestIndexFromEgo(
    const TrajectoryPoints& points)
{
    acfw::cs::client::CSValue csValue
        = acfw::cs::client::CSClient::instance().get(
            {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
                "ego_nearest_dist_threshold"});
    node_param_.ego_nearest_dist_threshold = csValue;
    csValue = acfw::cs::client::CSClient::instance().get(
        {CS_PLANNING_MOTION_VELOCITY_SMOOTHER_SPACE,
            "ego_nearest_yaw_threshold"});
    node_param_.ego_nearest_yaw_threshold = csValue;
    return motion_utils::findFirstNearestIndexWithSoftConstraints(points,
        current_pose_ptr_->pose,
        node_param_.ego_nearest_dist_threshold,
        node_param_.ego_nearest_yaw_threshold);
}

bool Motion_velocity_smoother::isReverse(const TrajectoryPoints& points) const
{
    if (points.empty())
        return true;

    return std::any_of(points.begin(), points.end(), [](auto& pt) {
        return pt.longitudinal_velocity_mps < 0;
    });
}
void Motion_velocity_smoother::flipVelocity(TrajectoryPoints& points) const
{
    for (auto& pt : points)
    {
        pt.longitudinal_velocity_mps *= -1.0;
    }
}

void Motion_velocity_smoother::publishStopWatchTime()
{
    ACRT::tier4_debug_msgs::msg::Float32Stamped calculation_time_data{};
    calculation_time_data.stamp = migration_utils::getTimeStampNow();
    calculation_time_data.data  = stop_watch_.toc();
    m_debug_calculation_timeProvider.sendEvent(&calculation_time_data);
}

size_t Motion_velocity_smoother::extractStopTrajectory(const TrajectoryPoints & traj, TrajectoryPoints & traj_extracted) const
{
    if(traj.size() < 2){
        traj_extracted = traj;
        InfoLog("size of trajectory < 2");
        return 0;
    }
    // 输入轨迹从后往前搜索，找到第一个速度为0的点
    for(int i = traj.size() - 2; i >= 0; --i){
        if(traj.at(i).longitudinal_velocity_mps > 1.0e-5){
            traj_extracted.assign(traj.begin(), traj.begin() + i + 2);
            return i + 2; // 第2个速度为0点的索引
        }
    }
    traj_extracted = traj;
    InfoLog("Can not find stop point");
    return 0;
}

void Motion_velocity_smoother::onTrajectoryState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTrajectoryState(ctx, state);
}
bool Motion_velocity_smoother::initTrajectory()
{
    return Motion_velocity_smootherBase::initTrajectory();
}
void Motion_velocity_smoother::onOverStopVelocityState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onOverStopVelocityState(ctx, state);
}
bool Motion_velocity_smoother::initOverStopVelocity()
{
    return Motion_velocity_smootherBase::initOverStopVelocity();
}
void Motion_velocity_smoother::onCurrentOdometryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onCurrentOdometryState(ctx, state);
}
bool Motion_velocity_smoother::initCurrentOdometry()
{
    return Motion_velocity_smootherBase::initCurrentOdometry();
}
void Motion_velocity_smoother::onCurrentTrajectoryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onCurrentTrajectoryState(ctx, state);
}
bool Motion_velocity_smoother::initCurrentTrajectory()
{
    return Motion_velocity_smootherBase::initCurrentTrajectory();
}
void Motion_velocity_smoother::onExternalVelocityLimitState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onExternalVelocityLimitState(ctx, state);
}
bool Motion_velocity_smoother::initExternalVelocityLimit()
{
    return Motion_velocity_smootherBase::initExternalVelocityLimit();
}
void Motion_velocity_smoother::onDistToStoplineState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onDistToStoplineState(ctx, state);
}
bool Motion_velocity_smoother::initDistToStopline()
{
    return Motion_velocity_smootherBase::initDistToStopline();
}
void Motion_velocity_smoother::onTrajectoryRawState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTrajectoryRawState(ctx, state);
}
bool Motion_velocity_smoother::initTrajectoryRaw()
{
    return Motion_velocity_smootherBase::initTrajectoryRaw();
}
void Motion_velocity_smoother::onVelocityLimitState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onVelocityLimitState(ctx, state);
}
bool Motion_velocity_smoother::initVelocityLimit()
{
    return Motion_velocity_smootherBase::initVelocityLimit();
}
void Motion_velocity_smoother::onTrajectoryVelLimState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTrajectoryVelLimState(ctx, state);
}
bool Motion_velocity_smoother::initTrajectoryVelLim()
{
    return Motion_velocity_smootherBase::initTrajectoryVelLim();
}
void Motion_velocity_smoother::onTrajectoryLataccFilteredState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTrajectoryLataccFilteredState(ctx, state);
}
bool Motion_velocity_smoother::initTrajectoryLataccFiltered()
{
    return Motion_velocity_smootherBase::initTrajectoryLataccFiltered();
}
void Motion_velocity_smoother::onTrajectorySteeringRateLimitedState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTrajectorySteeringRateLimitedState(
        ctx, state);
}
bool Motion_velocity_smoother::initTrajectorySteeringRateLimited()
{
    return Motion_velocity_smootherBase::initTrajectorySteeringRateLimited();
}
void Motion_velocity_smoother::onTrajectoryResampledState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTrajectoryResampledState(ctx, state);
}
bool Motion_velocity_smoother::initTrajectoryResampled()
{
    return Motion_velocity_smootherBase::initTrajectoryResampled();
}
void Motion_velocity_smoother::onDebugClosestVelocityState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onDebugClosestVelocityState(ctx, state);
}
bool Motion_velocity_smoother::initDebugClosestVelocity()
{
    return Motion_velocity_smootherBase::initDebugClosestVelocity();
}
void Motion_velocity_smoother::onDebugClosestAccState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onDebugClosestAccState(ctx, state);
}
bool Motion_velocity_smoother::initDebugClosestAcc()
{
    return Motion_velocity_smootherBase::initDebugClosestAcc();
}
void Motion_velocity_smoother::onDebugClosestJerkState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onDebugClosestJerkState(ctx, state);
}
bool Motion_velocity_smoother::initDebugClosestJerk()
{
    return Motion_velocity_smootherBase::initDebugClosestJerk();
}
void Motion_velocity_smoother::onDebugCalculationTimeState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onDebugCalculationTimeState(ctx, state);
}
bool Motion_velocity_smoother::initDebugCalculationTime()
{
    return Motion_velocity_smootherBase::initDebugCalculationTime();
}
void Motion_velocity_smoother::onDebugClosestMaxVelocityState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onDebugClosestMaxVelocityState(ctx, state);
}
bool Motion_velocity_smoother::initDebugClosestMaxVelocity()
{
    return Motion_velocity_smootherBase::initDebugClosestMaxVelocity();
}
void Motion_velocity_smoother::onForwardFilteredTrajectoryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onForwardFilteredTrajectoryState(ctx, state);
}
bool Motion_velocity_smoother::initForwardFilteredTrajectory()
{
    return Motion_velocity_smootherBase::initForwardFilteredTrajectory();
}
void Motion_velocity_smoother::onBackwardFilteredTrajectoryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onBackwardFilteredTrajectoryState(ctx, state);
}
bool Motion_velocity_smoother::initBackwardFilteredTrajectory()
{
    return Motion_velocity_smootherBase::initBackwardFilteredTrajectory();
}
void Motion_velocity_smoother::onMergedFilteredTrajectoryState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onMergedFilteredTrajectoryState(ctx, state);
}
bool Motion_velocity_smoother::initMergedFilteredTrajectory()
{
    return Motion_velocity_smootherBase::initMergedFilteredTrajectory();
}
void Motion_velocity_smoother::onClosestMergedVelocityState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onClosestMergedVelocityState(ctx, state);
}
bool Motion_velocity_smoother::initClosestMergedVelocity()
{
    return Motion_velocity_smootherBase::initClosestMergedVelocity();
}

void Motion_velocity_smoother::onTurnSignalPubState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onTurnSignalPubState(ctx, state);
}
bool Motion_velocity_smoother::initTurnSignalPub()
{
    return Motion_velocity_smootherBase::initTurnSignalPub();
}
void Motion_velocity_smoother::onHazardSignalPubState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onHazardSignalPubState(ctx, state);
}
bool Motion_velocity_smoother::initHazardSignalPub()
{
    return Motion_velocity_smootherBase::initHazardSignalPub();
}
void Motion_velocity_smoother::onLaterrPubState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Motion_velocity_smootherBase::onLaterrPubState(ctx, state);
}
bool Motion_velocity_smoother::initLaterrPub()
{
    return Motion_velocity_smootherBase::initLaterrPub();
}

// Export the runnable(Motion_velocity_smoother) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Motion_velocity_smoother)

}  // namespace motion_velocity_smoother