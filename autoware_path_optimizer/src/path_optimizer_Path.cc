#include "path_optimizer.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Path_optimizer::onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Path_optimizerBase::onPathSubState(ctx, state);
}


//It will be called when the message of the service is received
void Path_optimizer::onPathSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::Path* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::Path> path_msg = std::make_shared<AC_ROS::autoware_planning_msgs::msg::Path>();
    path_msg->header = event->header;
    path_msg->points = event->points;
    path_msg->left_bound = event->left_bound;
    path_msg->right_bound = event->right_bound;
    onPath(path_msg);
}


//It will be called when the body context is initialized
bool Path_optimizer::initPathSub()
{
    return Path_optimizerBase::initPathSub();
}




}
}