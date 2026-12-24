#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onExpandStopRangeSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onExpandStopRangeSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onExpandStopRangeSubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::ExpandStopRange* event)
{
    // mutex for vehicle_info_, stop_param_
    std::lock_guard<std::mutex> lock(mutex_);

    const auto & i = vehicle_info_;
    stop_param_.lateral_margin = event->expand_stop_range;
    stop_param_.stop_search_radius =
        stop_param_.step_length +
        std::hypot(i.vehicle_width_m / 2.0 + stop_param_.lateral_margin, i.vehicle_length_m / 2.0);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initExpandStopRangeSub()
{
    return Obstacle_stop_plannerBase::initExpandStopRangeSub();
}




}
