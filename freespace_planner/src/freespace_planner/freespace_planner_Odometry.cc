#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onOdomSubState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    // std::cout << "onOdomSubEvent" << std::endl;
    std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> sub_msg_ 
        = std::make_shared<AC_ROS::nav_msgs::msg::Odometry>();
    sub_msg_->header = event->header;
    sub_msg_->child_frame_id = event->child_frame_id;
    sub_msg_->pose = event->pose;
    sub_msg_->twist = event->twist;
    onOdometry(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initOdomSub()
{
    return Freespace_plannerBase::initOdomSub();
}




}
}