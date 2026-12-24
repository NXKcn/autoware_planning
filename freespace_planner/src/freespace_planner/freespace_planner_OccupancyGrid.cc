#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onOccupancyGridSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onOccupancyGridSubState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onOccupancyGridSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid* event)
{
    //TODO: you need to process this message
    // std::cout << "onOccupancyGridSubEvent" << std::endl;
    std::shared_ptr<AC_ROS::nav_msgs::msg::OccupancyGrid> sub_msg_ 
        = std::make_shared<AC_ROS::nav_msgs::msg::OccupancyGrid>();
    sub_msg_->header = event->header;
    sub_msg_->info = event->info;
    sub_msg_->data = event->data;
    onOccupancyGrid(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initOccupancyGridSub()
{
    return Freespace_plannerBase::initOccupancyGridSub();
}




}
}