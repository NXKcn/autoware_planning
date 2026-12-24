#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onOdometrysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onOdometrysubState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onOdometrysubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> sub_msg_ 
        = std::make_shared<AC_ROS::nav_msgs::msg::Odometry>();
    sub_msg_->header = event->header;
    sub_msg_->child_frame_id = event->child_frame_id;
    sub_msg_->pose = event->pose;
    sub_msg_->twist = event->twist;
    onOdom(sub_msg_);
}


//It will be called when the body context is initialized
bool Scenario_selector::initOdometrysub()
{
    return Scenario_selectorBase::initOdometrysub();
}




}
}