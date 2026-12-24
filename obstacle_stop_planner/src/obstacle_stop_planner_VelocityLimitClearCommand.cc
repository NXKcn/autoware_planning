#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onClearVelocityLimitPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onClearVelocityLimitPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initClearVelocityLimitPub()
{
    auto ret = Obstacle_stop_plannerBase::initClearVelocityLimitPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::allocate(m_clear_velocity_limit_pubProvider.get());
    m_clear_velocity_limit_pubProvider->sendEvent(event);
    ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::free(event, m_clear_velocity_limit_pubProvider.get());
#endif

    return ret;
}




}