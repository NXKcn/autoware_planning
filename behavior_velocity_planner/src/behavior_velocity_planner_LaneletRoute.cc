#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubRouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubRouteState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubRouteEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    AC_ROS::autoware_planning_msgs::msg::LaneletRoute route_msg;
    route_msg.header = event->header;
    route_msg.start_pose = event->start_pose;
    route_msg.goal_pose = event->goal_pose;
    route_msg.segments = event->segments;
    route_msg.uuid = event->uuid;
    planner_data_.route_handler_->setRoute(route_msg);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubRoute()
{
    return Behavior_velocity_plannerBase::initSubRoute();
}




}
}