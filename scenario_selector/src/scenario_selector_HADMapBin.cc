#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onVectormapsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onVectormapsubState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onVectormapsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin>();
    sub_msg_->header = event->header;
    sub_msg_->format_version = event->format_version;
    sub_msg_->data = event->data;
    sub_msg_->map_format = event->map_format;
    sub_msg_->map_version = event->map_version;
    onMap(sub_msg_);
}


//It will be called when the body context is initialized
bool Scenario_selector::initVectormapsub()
{
    return Scenario_selectorBase::initVectormapsub();
}




}
}