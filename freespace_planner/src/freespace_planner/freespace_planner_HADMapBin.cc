#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onSubLaneletMapState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSubLaneletMapState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onSubLaneletMapEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    //TODO: you need to process this message
    // std::cout << "onSubLaneletMapEvent" << std::endl;
    std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin>();
    sub_msg_->header = event->header;
    sub_msg_->map_format = event->map_format;
    sub_msg_->format_version = event->format_version;
    sub_msg_->map_version = event->map_version;
    sub_msg_->data = event->data;
    
    lanelet_map_ptr_ = std::make_shared<lanelet::LaneletMap>();
    lanelet::utils::conversion::fromBinMsg(*sub_msg_, lanelet_map_ptr_);
}




//It will be called when the body context is initialized
bool Freespace_planner::initSubLaneletMap()
{
    return Freespace_plannerBase::initSubLaneletMap();
}




}
}