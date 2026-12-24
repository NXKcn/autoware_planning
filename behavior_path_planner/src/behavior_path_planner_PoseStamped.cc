#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onPosestampedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onPosestampedsubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onPosestampedsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::PoseStamped* event)
{
    //TODO: you need to process this message
    // AC_ROS::geometry_msgs::msg::PoseStamped sub_msg_;
    // sub_msg_.header = event->header;
    // sub_msg_.pose = event->pose;
    // onPoseStamped(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initPosestampedsub()
{
    return Behavior_path_plannerBase::initPosestampedsub();
}




}
}