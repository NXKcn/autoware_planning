#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onAccelerationsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onAccelerationsubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onAccelerationsubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event)
{
    //TODO: you need to process this message
    AC_ROS::geometry_msgs::msg::AccelWithCovarianceStamped sub_msg_;
    sub_msg_.header = event->header;
    sub_msg_.accel = event->accel;
    onAcceleration(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initAccelerationsub()
{
    return Behavior_path_plannerBase::initAccelerationsub();
}




}
}