#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onMarkerarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onMarkerarraypubState(ctx, state);
}


//It will be called when the body context is initialized
bool Mission_planner::initMarkerarraypub()
{
    auto ret = Mission_plannerBase::initMarkerarraypub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_markerArrayPubProvider);
    m_markerArrayPubProvider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_markerArrayPubProvider);
#endif

    return ret;
}




}
}