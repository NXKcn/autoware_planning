#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubVirtualTrafficLightStatesState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubVirtualTrafficLightStatesState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubVirtualTrafficLightStatesEvent(const core::ContextInfo&, const ACRT::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    auto virtual_traffic_light_states = std::make_shared<AC_ROS::tier4_v2x_msgs::msg::VirtualTrafficLightStateArray>();
    virtual_traffic_light_states->stamp = event->stamp;
    virtual_traffic_light_states->states = event->states;
    planner_data_.virtual_traffic_light_states = std::move(virtual_traffic_light_states);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubVirtualTrafficLightStates()
{
    return Behavior_velocity_plannerBase::initSubVirtualTrafficLightStates();
}




}
}