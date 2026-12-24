#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugMsgPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugMsgPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugMsgPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugMsgPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_debug_msgs::msg::StringStamped::allocate(&m_debug_msg_pubProvider);
    m_debug_msg_pubProvider.sendEvent(event);
    ACRT::tier4_debug_msgs::msg::StringStamped::free(event, &m_debug_msg_pubProvider);
#endif

    return ret;
}




}
}