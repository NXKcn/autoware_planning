#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onPathwithlaneidpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onPathwithlaneidpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initPathwithlaneidpub()
{
    auto ret = Behavior_path_plannerBase::initPathwithlaneidpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId::allocate(&m_pathWithLaneIdPubProvider);
    m_pathWithLaneIdPubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId::free(event, &m_pathWithLaneIdPubProvider);
#endif

    return ret;
}

void Behavior_path_planner::publishPathwithlaneid(const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId> event)
{
    ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId pub_msg_;
    pub_msg_.header = event->header;
    pub_msg_.points = event->points;
    pub_msg_.drivable_area = event->drivable_area;
    m_pathWithLaneIdPubProvider.sendEvent(&pub_msg_);
}


}
}
