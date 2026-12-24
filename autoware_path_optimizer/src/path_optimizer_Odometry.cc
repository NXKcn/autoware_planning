#include "path_optimizer.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Path_optimizer::onEgoOdomSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Path_optimizerBase::onEgoOdomSubState(ctx, state);
}


//It will be called when the message of the service is received
void Path_optimizer::onEgoOdomSubEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    ego_odom_sub_ptr_ = std::make_shared<AC_ROS::nav_msgs::msg::Odometry>();
    ego_odom_sub_ptr_->header = event->header;
    ego_odom_sub_ptr_->child_frame_id = event->child_frame_id;
    ego_odom_sub_ptr_->pose = event->pose;
    ego_odom_sub_ptr_->twist = event->twist;
}


//It will be called when the body context is initialized
bool Path_optimizer::initEgoOdomSub()
{
    return Path_optimizerBase::initEgoOdomSub();
}




}
}