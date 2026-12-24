#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onSubControlModeState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubControlModeState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubControlModeEvent(const core::ContextInfo&, const ACRT::autoware_auto_vehicle_msgs::msg::ControlModeReport* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubControlModeEvent" << std::endl;
    std::shared_ptr<AC_ROS::autoware_auto_vehicle_msgs::msg::ControlModeReport> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_auto_vehicle_msgs::msg::ControlModeReport>();
    sub_msg_->stamp = event->stamp;
    sub_msg_->mode = event->mode;
    onControlMode(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubControlMode()
{
    return Freespace_plannerBase::initSubControlMode();
}




}
}