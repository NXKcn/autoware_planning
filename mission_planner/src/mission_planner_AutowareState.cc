#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onAutowarestatesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onAutowarestatesubState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onAutowarestatesubEvent(const core::ContextInfo&, const ACRT::autoware_auto_system_msgs::msg::AutowareState* event)
{
    //TODO: you need to process this message
    autoware_state_ = event->state;
}


//It will be called when the body context is initialized
bool Mission_planner::initAutowarestatesub()
{
    return Mission_plannerBase::initAutowarestatesub();
}




}
}