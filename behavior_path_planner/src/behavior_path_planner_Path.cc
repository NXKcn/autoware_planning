#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onPathpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onPathpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initPathpub()
{
    auto ret = Behavior_path_plannerBase::initPathpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Path::allocate(&m_pathPubProvider);
    m_pathPubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Path::free(event, &m_pathPubProvider);
#endif

    return ret;
}


void Behavior_path_planner::publishPath(const AC_ROS::autoware_auto_planning_msgs::msg::Path* event)
{
    ACRT::autoware_auto_planning_msgs::msg::Path pub_msg_;
    pub_msg_.header = event->header;
    pub_msg_.points = event->points;
    pub_msg_.drivable_area = event->drivable_area;
    m_pathPubProvider.sendEvent(&pub_msg_);
    
    // std::cout << " pub_msg_.points.size() = " << (int)pub_msg_.points.size() << std::endl;
    // for(auto ptr = pub_msg_.points.begin();ptr < pub_msg_.points.end();ptr++){
    //     std::cout << " path.x = " << ptr->pose.position.x << " y = " << ptr->pose.position.y 
    //         << " z = " << ptr->pose.position.z << std::endl;
    // }
}



}
}
