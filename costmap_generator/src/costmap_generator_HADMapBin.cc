#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onVectormapsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onVectormapsubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onVectormapsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> sub_msg = 
        std::make_shared<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin>();
    sub_msg->header = event->header;
    sub_msg->map_format = event->map_format;
    sub_msg->format_version = event->format_version;
    sub_msg->map_version = event->map_version;
    sub_msg->data = event->data;
    onLaneletMapBin(sub_msg);
}


//It will be called when the body context is initialized
bool Costmap_generator::initVectormapsub()
{
    return Costmap_generatorBase::initVectormapsub();
}




}
}