#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onIsAvoidanceSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onIsAvoidanceSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_avoidance_planner::onIsAvoidanceSubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::EnableAvoidance* event)
{
    //TODO: you need to process this message
    enable_avoidance_ = event->enable_avoidance;
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initIsAvoidanceSub()
{
    return Obstacle_avoidance_plannerBase::initIsAvoidanceSub();
}




}
}