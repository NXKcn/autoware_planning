#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onOdomSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_avoidance_planner::onOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    current_twist_ptr_ = std::make_unique<AC_ROS::geometry_msgs::msg::TwistStamped>();
    current_twist_ptr_->header = event->header;
    current_twist_ptr_->twist = event->twist.twist;

    current_pose_ptr_ = std::make_unique<AC_ROS::geometry_msgs::msg::PoseStamped>();
    current_pose_ptr_->header = event->header;
    current_pose_ptr_->pose = event->pose.pose;
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initOdomSub()
{
    return Obstacle_avoidance_plannerBase::initOdomSub();
}




}
}