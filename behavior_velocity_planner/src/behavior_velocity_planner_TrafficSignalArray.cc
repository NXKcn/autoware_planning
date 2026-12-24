#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubTrafficSignalsState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubTrafficSignalsState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubTrafficSignalsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);

    for (const auto & signal : event->signals) {
        AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped traffic_signal;
        traffic_signal.header = event->header;
        traffic_signal.signal = signal;
        planner_data_.traffic_light_id_map[signal.map_primitive_id] = traffic_signal;
    }
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubTrafficSignals()
{
    return Behavior_velocity_plannerBase::initSubTrafficSignals();
}


//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubExternalTrafficSignalsState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubExternalTrafficSignalsState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubExternalTrafficSignalsEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::TrafficSignalArray* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & signal : event->signals) {
        AC_ROS::autoware_auto_perception_msgs::msg::TrafficSignalStamped traffic_signal;
        traffic_signal.header = event->header;
        traffic_signal.signal = signal;
        planner_data_.external_traffic_light_id_map[signal.map_primitive_id] = traffic_signal;
    }
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubExternalTrafficSignals()
{
    return Behavior_velocity_plannerBase::initSubExternalTrafficSignals();
}




}
}