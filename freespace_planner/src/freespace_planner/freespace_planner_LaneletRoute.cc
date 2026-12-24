#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onRouteSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onRouteSubState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onRouteSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::LaneletRoute* event)
{
    //TODO: you need to process this message
    // std::cout << "onRouteSubEvent" << std::endl;
    std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::LaneletRoute> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_planning_msgs::msg::LaneletRoute>();
    sub_msg_->header = event->header;
    sub_msg_->start_pose = event->start_pose;
    sub_msg_->goal_pose = event->goal_pose;
    sub_msg_->segments = event->segments;
    sub_msg_->uuid = event->uuid;
    onRoute(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initRouteSub()
{
    return Freespace_plannerBase::initRouteSub();
}




}
}