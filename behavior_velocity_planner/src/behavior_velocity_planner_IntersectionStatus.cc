#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubExternalIntersectionStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubExternalIntersectionStatesState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubExternalIntersectionStatesEvent(const core::ContextInfo&, const ACRT::tier4_api_msgs::msg::IntersectionStatus* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    AC_ROS::tier4_api_msgs::msg::IntersectionStatus intersection_status;
    intersection_status.header = event->header;
    intersection_status.status = event->status;
    planner_data_.external_intersection_status_input = intersection_status;
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubExternalIntersectionStates()
{
    return Behavior_velocity_plannerBase::initSubExternalIntersectionStates();
}




}
}