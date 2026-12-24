#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onRoutesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onRoutesubState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onRoutesubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::LaneletRoute> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_planning_msgs::msg::LaneletRoute>();
    sub_msg_->header = event->header;
    sub_msg_->goal_pose = event->goal_pose;
    sub_msg_->segments = event->segments;
    sub_msg_->start_pose = event->start_pose;
    sub_msg_->uuid = event->uuid;
    onRoute(sub_msg_);
}


//It will be called when the body context is initialized
bool Scenario_selector::initRoutesub()
{
    return Scenario_selectorBase::initRoutesub();
}




}
}