#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubLaneletMapState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubLaneletMapState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubLaneletMapEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);

    // Load map
    AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin map_msg;
    map_msg.header = event->header;
    map_msg.map_format = event->map_format;
    map_msg.format_version = event->format_version;
    map_msg.map_version = event->map_version;
    map_msg.data = event->data;
    
    // planner_data_.route_handler_ = std::make_shared<route_handler::RouteHandler>(map_msg);
    planner_data_.route_handler_->setMap(map_msg);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubLaneletMap()
{
    return Behavior_velocity_plannerBase::initSubLaneletMap();
}




}
}