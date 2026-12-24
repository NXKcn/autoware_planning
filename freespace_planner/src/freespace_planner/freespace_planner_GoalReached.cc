#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onSubPlanningStatusState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubPlanningStatusState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubPlanningStatusEvent(const core::ContextInfo&, const ACRT::kq_msgs::msg::GoalReached* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubPlanningStatusEvent" << std::endl;
    std::shared_ptr<AC_ROS::kq_msgs::msg::GoalReached> sub_msg_ 
        = std::make_shared<AC_ROS::kq_msgs::msg::GoalReached>();
    sub_msg_->header = event->header;
    sub_msg_->status = event->status;
    planningStatus_callback(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSubPlanningStatus()
{
    return Freespace_plannerBase::initSubPlanningStatus();
}




}
}