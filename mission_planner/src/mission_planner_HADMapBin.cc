#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onHadmapbinsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onHadmapbinsubState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onHadmapbinsubEvent(const core::ContextInfo&, const ACRT::autoware_auto_mapping_msgs::msg::HADMapBin* event)
{
    //TODO: you need to process this message
    HADMapBin had_map_bin;
    had_map_bin.header = event->header;
    had_map_bin.map_format = event->map_format;
    had_map_bin.format_version = event->format_version;
    had_map_bin.map_version = event->map_version;
    had_map_bin.data = event->data;
    planner_->map_callback(&had_map_bin);
}


//It will be called when the body context is initialized
bool Mission_planner::initHadmapbinsub()
{
    return Mission_plannerBase::initHadmapbinsub();
}

}
}