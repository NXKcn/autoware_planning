#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onPathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onPathPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initPathPub()
{
    auto ret = Behavior_velocity_plannerBase::initPathPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Path::allocate(m_path_pubProvider.get());
    m_path_pubProvider->sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Path::free(event, m_path_pubProvider.get());
#endif

    return ret;
}

void Behavior_velocity_planner::publishPathMsg(const AC_ROS::autoware_auto_planning_msgs::msg::Path & msg)
{
    auto event = ACRT::autoware_auto_planning_msgs::msg::Path::allocate(m_path_pubProvider.get());
    event->header = msg.header;
    event->points = msg.points;
    event->drivable_area = msg.drivable_area;

    m_path_pubProvider->sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Path::free(event, m_path_pubProvider.get());
}

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onHumblePathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onHumblePathPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initHumblePathPub()
{
    auto ret = Behavior_velocity_plannerBase::initHumblePathPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_planning_msgs::msg::Path::allocate(m_humble_path_pubProvider.get());
    m_humble_path_pubProvider->sendEvent(event);
    ACRT::autoware_planning_msgs::msg::Path::free(event, m_humble_path_pubProvider.get());
#endif

    return ret;
}


}
}