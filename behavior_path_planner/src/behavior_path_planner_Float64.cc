#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onUniformcompactionsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onUniformcompactionsubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onUniformcompactionsubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Float64* event)
{
    //TODO: you need to process this message
    AC_ROS::std_msgs::msg::Float64 sub_msg_;
    sub_msg_.data = event->data;
    onUniformCompaction(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initUniformcompactionsub()
{
    return Behavior_path_plannerBase::initUniformcompactionsub();
}




}
}