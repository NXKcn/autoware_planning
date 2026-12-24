#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onTurnindicatorscommandpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onTurnindicatorscommandpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initTurnindicatorscommandpub()
{
    auto ret = Behavior_path_plannerBase::initTurnindicatorscommandpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand::allocate(&m_turnIndicatorsCommandPubProvider);
    m_turnIndicatorsCommandPubProvider.sendEvent(event);
    ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand::free(event, &m_turnIndicatorsCommandPubProvider);
#endif

    return ret;
}

void Behavior_path_planner::publishTurnindicatorscommand(const AC_ROS::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand* event)
{
    ACRT::autoware_auto_vehicle_msgs::msg::TurnIndicatorsCommand pub_msg_;
    pub_msg_.stamp = event->stamp;
    pub_msg_.command = event->command;
    m_turnIndicatorsCommandPubProvider.sendEvent(&pub_msg_);
}


}
}