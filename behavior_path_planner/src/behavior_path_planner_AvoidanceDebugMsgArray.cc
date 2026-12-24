#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onAvoidancedebugmsgarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onAvoidancedebugmsgarraypubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initAvoidancedebugmsgarraypub()
{
    auto ret = Behavior_path_plannerBase::initAvoidancedebugmsgarraypub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::AvoidanceDebugMsgArray::allocate(&m_avoidanceDebugMsgArrayPubProvider);
    m_avoidanceDebugMsgArrayPubProvider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::AvoidanceDebugMsgArray::free(event, &m_avoidanceDebugMsgArrayPubProvider);
#endif

    return ret;
}

void Behavior_path_planner::publishAvoidancedebugmsgarray(
    const std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::AvoidanceDebugMsgArray> event)
{
    ACRT::tier4_planning_msgs::msg::AvoidanceDebugMsgArray pub_msg_;
    pub_msg_.header = event->header;
    pub_msg_.avoidance_info = event->avoidance_info;
    m_avoidanceDebugMsgArrayPubProvider.sendEvent(&pub_msg_);
}


}
}
