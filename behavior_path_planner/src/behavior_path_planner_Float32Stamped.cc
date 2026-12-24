#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onLaterrsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onLaterrsubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onLaterrsubEvent(const core::ContextInfo&, const ACRT::tier4_debug_msgs::msg::Float32Stamped* event)
{
    //TODO: you need to process this message
    AC_ROS::tier4_debug_msgs::msg::Float32Stamped sub_msg_;
    sub_msg_.stamp = event->stamp;
    sub_msg_.data = event->data;
    onCurrentLatErr(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initLaterrsub()
{
    return Behavior_path_plannerBase::initLaterrsub();
}




}
}