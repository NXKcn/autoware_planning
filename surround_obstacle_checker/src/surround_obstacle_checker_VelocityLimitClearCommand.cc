#include "surround_obstacle_checker.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace surround_obstacle_checker
{

//It will be called when the state of the service is changed
void Surround_obstacle_checker::onClearVelocityLimitPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Surround_obstacle_checkerBase::onClearVelocityLimitPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Surround_obstacle_checker::initClearVelocityLimitPub()
{
    auto ret = Surround_obstacle_checkerBase::initClearVelocityLimitPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::allocate(&m_clear_velocity_limit_pubProvider);
    m_clear_velocity_limit_pubProvider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::free(event, &m_clear_velocity_limit_pubProvider);
#endif

    return ret;
}




}
