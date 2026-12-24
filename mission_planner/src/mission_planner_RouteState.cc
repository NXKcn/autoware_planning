#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onRoutestatepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onRoutestatepubState(ctx, state);
}


//It will be called when the body context is initialized
bool Mission_planner::initRoutestatepub()
{
    auto ret = Mission_plannerBase::initRoutestatepub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_adapi_v1_msgs::msg::RouteState::allocate(&m_routeStatePubProvider);
    m_routeStatePubProvider.sendEvent(event);
    ACRT::autoware_adapi_v1_msgs::msg::RouteState::free(event, &m_routeStatePubProvider);
#endif

    return ret;
}




}
}