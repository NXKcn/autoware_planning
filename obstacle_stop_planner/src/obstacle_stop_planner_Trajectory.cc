#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onTrajectorySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onTrajectorySubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onTrajectorySubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    mutex_.lock();
    // NOTE: these variables must not be referenced for multithreading
    const auto vehicle_info = vehicle_info_;
    const auto stop_param = stop_param_;
    const auto obstacle_ros_pointcloud_ptr = obstacle_ros_pointcloud_ptr_;
    const auto object_ptr = object_ptr_;
    const auto current_velocity_ptr = current_velocity_ptr_;
    const auto current_acceleration_ptr = current_acceleration_ptr_;
    mutex_.unlock();

    {
        // std::cout<<" onTrigger "<<std::endl;
        const auto waiting = [this](const auto & str) {
            WarnLogThrottle(5000, "waiting for %s ...", str);
        };

        if (!object_ptr) {
            waiting("perception object");
            return;
        }

        // if (!obstacle_ros_pointcloud_ptr) {
        // waiting("obstacle pointcloud");
        // return;
        // }

        if (!current_velocity_ptr) {
            waiting("current velocity");
            return;
        }

        if (!current_acceleration_ptr) {
            waiting("current acceleration");
            return;
        }

        if (event->points.empty()) {
            waiting("input traj is empty");
            return;
        }
    }

    const auto current_vel = current_velocity_ptr->twist.twist.linear.x;
    const auto current_acc = current_acceleration_ptr->accel.accel.linear.x;

    // TODO(someone): support backward path
    const auto is_driving_forward = motion_utils::isDrivingForwardWithTwist(event->points);
    is_driving_forward_ = is_driving_forward ? is_driving_forward.get() : is_driving_forward_;

    // if (!is_driving_forward_) {
    //     WarnLogThrottle(3000, "Backward path is NOT supported. publish input as it is.");
    //     m_trajectory_pubProvider->sendEvent(const_cast<ACRT::autoware_auto_planning_msgs::msg::Trajectory*>(event));
    //     return;
    // }

    PlannerData planner_data{};


    planner_data.current_pose = current_velocity_ptr_->pose.pose;
    // std::cout<<"@@@ event->header.stamp "<< event->header.stamp.sec << " "<< event->header.stamp.nanosec<<
    // " event->header.frame_id "<< event->header.frame_id<<std::endl;

    TrajectoryPoints output_trajectory_points =
        motion_utils::convertToTrajectoryPointArray(*event);

    // trim trajectory from self pose
    const auto base_trajectory = trimTrajectoryWithIndexFromSelfPose(
        motion_utils::convertToTrajectoryPointArray(*event), planner_data.current_pose,
        planner_data.trajectory_trim_index);
    // extend trajectory to consider obstacles after the goal
    const auto extend_trajectory = extendTrajectory(base_trajectory, stop_param.extend_distance);
    // decimate trajectory for calculation cost
    const auto decimate_trajectory = decimateTrajectory(
        extend_trajectory, stop_param.step_length, planner_data.decimate_trajectory_index_map);

    // std::cout<<"@@@ planner_data.current_pose.position.x: "<<planner_data.current_pose.position.x<<" planner_data.current_pose.position.y "
    // <<planner_data.current_pose.position.y<<std::endl;
    // std::cout<<"@@@ planner_data.trajectory_trim_index: "<<planner_data.trajectory_trim_index<<std::endl;
    // std::cout<<"@@@ output_trajectory_points: "<<output_trajectory_points.size()<<std::endl;
    // std::cout<<"@@@ base_trajectory.size(): "<<base_trajectory.size()<<std::endl;
    // std::cout<<"@@@ extend_trajectory.size(): "<<extend_trajectory.size()<<std::endl;
    // std::cout<<"@@@ decimate_trajectory.size(): "<<decimate_trajectory.size()<<std::endl;
    // 采样为 step_length， decimate_trajectory_index_map：在 index_map 中记录新插入点在输出轨迹中的索引以及其对应的原始轨迹中的索引。
    // search obstacles within slow-down/collision area
    // searchObstacle(
    //   decimate_trajectory, output_trajectory_points, planner_data, event->header, vehicle_info,
    //   stop_param, obstacle_ros_pointcloud_ptr);

    bool use_point_cloud = false;
    if(use_point_cloud){
        searchObstacle(
        decimate_trajectory, output_trajectory_points, planner_data, event->header, vehicle_info,
        stop_param, obstacle_ros_pointcloud_ptr);
    }else{
        searchObstacleWithObject(
        decimate_trajectory, output_trajectory_points, planner_data, event->header, stop_param);
    }
    
    // insert slow-down-section/stop-point
    // 看看作用
    if(true){
        insertVelocity(output_trajectory_points, planner_data, event->header, 
                        vehicle_info, current_acc, current_vel, stop_param);
        // std::cout<<" @@@@ insertVelocity "<<std::endl;

        const auto no_slow_down_section = !planner_data.slow_down_require && !latest_slow_down_section_;
        const auto no_hunting = getSecFromDuration(getDuration(event->header.stamp, last_detect_time_slowdown_point_))
                                > node_param_.hunting_threshold;
        if (node_param_.enable_slow_down && no_slow_down_section && set_velocity_limit_ && no_hunting) {
            resetExternalVelocityLimit(current_acc, current_vel);
        }
    }

    // raise lower of dumpbed
    if (planningStatus_ == 2 && controlData_ == 1  && is_driving_forward_) {
        raiseLowerOfDumpbed(stop_param_.lift_position_distance, output_trajectory_points);
        // std::cout<<"stop_param_.lift_position_distance:"<<stop_param_.lift_position_distance<<std::endl;
    }

    auto trajectory_ac_ros = motion_utils::convertToTrajectory(output_trajectory_points);
    Trajectory trajectory;
    trajectory.points = std::move(trajectory_ac_ros.points);
    publishDebugData(planner_data, current_acc, current_vel);

    trajectory.header = event->header;
    m_trajectory_pubProvider->sendEvent(&trajectory);

}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initTrajectorySub()
{
    return Obstacle_stop_plannerBase::initTrajectorySub();
}


//It will be called when the state of the service is changed
void Obstacle_stop_planner::onTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onTrajectoryPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initTrajectoryPub()
{
    auto ret = Obstacle_stop_plannerBase::initTrajectoryPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(m_trajectory_pubProvider.get());
    m_trajectory_pubProvider->sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, m_trajectory_pubProvider.get());
#endif

    return ret;
}




}
