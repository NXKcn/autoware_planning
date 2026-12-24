#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onStopReasonPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onStopReasonPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initStopReasonPub()
{
    auto ret = Obstacle_stop_plannerBase::initStopReasonPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::diagnostic_msgs::msg::DiagnosticStatus::allocate(m_stop_reason_pubProvider.get());
    m_stop_reason_pubProvider->sendEvent(event);
    ACRT::diagnostic_msgs::msg::DiagnosticStatus::free(event, m_stop_reason_pubProvider.get());
#endif

    return ret;
}




}
