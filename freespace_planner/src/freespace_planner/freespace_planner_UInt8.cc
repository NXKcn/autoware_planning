#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onSubControlDataState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubControlDataState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubControlDataEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::UInt8* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubControlDataEvent" << std::endl;
    std::shared_ptr<AC_ROS::std_msgs::msg::UInt8> sub_msg_ 
        = std::make_shared<AC_ROS::std_msgs::msg::UInt8>();
    sub_msg_->data = event->data;
    controlData_callback(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubControlData()
{
    return Freespace_plannerBase::initSubControlData();
}


//It will be called when the state of the service is changed
void Freespace_planner::onSubReplanCountThresholdDataState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubReplanCountThresholdDataState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubReplanCountThresholdDataEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::UInt8* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::std_msgs::msg::UInt8> sub_msg_ 
        = std::make_shared<AC_ROS::std_msgs::msg::UInt8>();
    sub_msg_->data = event->data;
    replan_count_threshold_callback(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubReplanCountThresholdData()
{
    return Freespace_plannerBase::initSubReplanCountThresholdData();
}

}
}