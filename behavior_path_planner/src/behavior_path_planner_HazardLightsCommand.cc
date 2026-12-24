#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onHazardlightscommandpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onHazardlightscommandpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initHazardlightscommandpub()
{
    auto ret = Behavior_path_plannerBase::initHazardlightscommandpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommand::allocate(&m_hazardLightsCommandPubProvider);
    m_hazardLightsCommandPubProvider.sendEvent(event);
    ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommand::free(event, &m_hazardLightsCommandPubProvider);
#endif

    return ret;
}

void Behavior_path_planner::publishHazardlightscommand(const AC_ROS::autoware_auto_vehicle_msgs::msg::HazardLightsCommand* event)
{
    ACRT::autoware_auto_vehicle_msgs::msg::HazardLightsCommand pub_msg_;
    pub_msg_.command = event->command;
    pub_msg_.stamp = event->stamp;
    m_hazardLightsCommandPubProvider.sendEvent(&pub_msg_);
}


}
}