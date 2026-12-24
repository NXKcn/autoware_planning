#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onKinematicStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onKinematicStateSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onKinematicStateSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    std::lock_guard<std::mutex> lock(mutex_);
    current_velocity_ptr_ = std::make_shared<ACRT::nav_msgs::msg::Odometry>(*event);
    PoseStamped pose;
    pose.header = current_velocity_ptr_->header;
    pose.pose = current_velocity_ptr_->pose.pose;

    if (arrival_checker_->is_lift_arrived(pose, stop_param_.arrival_check_lift_distance) 
        && planningStatus_ == 2 && controlData_ == 1 && is_driving_forward_) {
        is_stopped_ = true;
        change_state();
        // std::cout << "arr_stop_point" << std::endl;
    } else {
        is_stopped_ = false;
        change_state();
    }
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initKinematicStateSub()
{
    return Obstacle_stop_plannerBase::initKinematicStateSub();
}




}
