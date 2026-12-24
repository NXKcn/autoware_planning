#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubExternalCrosswalkStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubExternalCrosswalkStatesState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubExternalCrosswalkStatesEvent(const core::ContextInfo&, const ACRT::tier4_api_msgs::msg::CrosswalkStatus* event)
{
    std::lock_guard<std::mutex> lock(mutex_);
    AC_ROS::tier4_api_msgs::msg::CrosswalkStatus crosswalk_status;
    crosswalk_status.header = event->header;
    crosswalk_status.status = event->status;
    planner_data_.external_crosswalk_status_input = crosswalk_status;
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubExternalCrosswalkStates()
{
    return Behavior_velocity_plannerBase::initSubExternalCrosswalkStates();
}




}
}