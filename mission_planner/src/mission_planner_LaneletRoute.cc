#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onRoutepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onRoutepubState(ctx, state);
}


//It will be called when the body context is initialized
bool Mission_planner::initRoutepub()
{
    auto ret = Mission_plannerBase::initRoutepub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_planning_msgs::msg::LaneletRoute::allocate(&m_routePubProvider);
    m_routePubProvider.sendEvent(event);
    ACRT::autoware_planning_msgs::msg::LaneletRoute::free(event, &m_routePubProvider);
#endif

    return ret;
}




}
}