#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubExternalVelocityLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubExternalVelocityLimitState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubExternalVelocityLimitEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event)
{
    //TODO: you need to process this message
    AC_ROS::tier4_planning_msgs::msg::VelocityLimit velocity_limit;
    velocity_limit.stamp = event->stamp;
    velocity_limit.max_velocity = event->max_velocity;
    velocity_limit.use_constraints = event->use_constraints;
    velocity_limit.constraints = event->constraints;
    velocity_limit.sender = event->sender;
    planner_data_.external_velocity_limit = velocity_limit;
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubExternalVelocityLimit()
{
    return Behavior_velocity_plannerBase::initSubExternalVelocityLimit();
}




}
}