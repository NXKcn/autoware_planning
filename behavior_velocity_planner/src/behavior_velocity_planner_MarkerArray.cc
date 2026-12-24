#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onDebugVizPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onDebugVizPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initDebugVizPub()
{
    auto ret = Behavior_velocity_plannerBase::initDebugVizPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_debug_viz_pubProvider);
    m_debug_viz_pubProvider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_debug_viz_pubProvider);
#endif

    return ret;
}


}
}