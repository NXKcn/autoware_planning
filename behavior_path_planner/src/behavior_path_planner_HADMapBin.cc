#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onHadmapbinsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onHadmapbinsubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onHadmapbinsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    //TODO: you need to process this message
    // std::cout << " onHadmapbinsubEvent:event->format_version = " << event->format_version << std::endl;
    AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin sub_msg_;
    sub_msg_.header = event->header;
    sub_msg_.format_version = event->format_version;
    sub_msg_.map_format = event->map_format;
    sub_msg_.map_version = event->map_version;
    sub_msg_.data = event->data;
    onMap(&sub_msg_);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initHadmapbinsub()
{
    return Behavior_path_plannerBase::initHadmapbinsub();
}




}
}
