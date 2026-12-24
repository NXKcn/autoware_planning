#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubAccelerationState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubAccelerationState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubAccelerationEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    planner_data_.current_acceleration->header = event->header;
    planner_data_.current_acceleration->accel = event->accel;
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubAcceleration()
{
    return Behavior_velocity_plannerBase::initSubAcceleration();
}




}
}