#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onOccupancygridsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onOccupancygridsubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onOccupancygridsubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid* event)
{
    //TODO: you need to process this message
    AC_ROS::nav_msgs::msg::OccupancyGrid sub_msg_;
    sub_msg_.header = event->header;
    sub_msg_.info = event->info;
    sub_msg_.data = event->data;
    onOccupancyGrid(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initOccupancygridsub()
{
    return Behavior_path_plannerBase::initOccupancygridsub();
}




}
}