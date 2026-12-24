#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onSubAutowareStateState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubAutowareStateState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubAutowareStateEvent(const core::ContextInfo&, const ACRT::autoware_auto_system_msgs::msg::AutowareState* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubAutowareStateEvent" << std::endl;
    autoware_state_ = std::make_shared<AC_ROS::autoware_auto_system_msgs::msg::AutowareState>();
    autoware_state_->stamp = event->stamp;
    autoware_state_->state = event->state;
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubAutowareState()
{
    return Freespace_plannerBase::initSubAutowareState();
}




}
}