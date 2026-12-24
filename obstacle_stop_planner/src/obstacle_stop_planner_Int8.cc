#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onPrioritySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onPrioritySubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onPrioritySubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Int8* event)
{
    mine_drive_limit_priority_ = event->data;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initPrioritySub()
{
    return Obstacle_stop_plannerBase::initPrioritySub();
}




}
