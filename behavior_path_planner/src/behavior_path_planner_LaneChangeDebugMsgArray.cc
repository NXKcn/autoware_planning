#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onLanechangedebugmsgarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onLanechangedebugmsgarraypubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initLanechangedebugmsgarraypub()
{
    auto ret = Behavior_path_plannerBase::initLanechangedebugmsgarraypub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::LaneChangeDebugMsgArray::allocate(&m_laneChangeDebugMsgArrayPubProvider);
    m_laneChangeDebugMsgArrayPubProvider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::LaneChangeDebugMsgArray::free(event, &m_laneChangeDebugMsgArrayPubProvider);
#endif

    return ret;
}

void Behavior_path_planner::publishLanechangedebugmsgarray(
    const std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::LaneChangeDebugMsgArray> event)
{
    ACRT::tier4_planning_msgs::msg::LaneChangeDebugMsgArray pub_msg_;
    pub_msg_.header = event->header;
    pub_msg_.lane_change_info = event->lane_change_info;
    m_laneChangeDebugMsgArrayPubProvider.sendEvent(&pub_msg_);
}


}
}
