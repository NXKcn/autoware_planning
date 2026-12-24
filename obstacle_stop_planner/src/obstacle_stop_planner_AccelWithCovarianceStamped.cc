#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{
//It will be called when the state of the service is changed
void Obstacle_stop_planner::onAccelerationSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onAccelerationSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onAccelerationSubEvent(const core::ContextInfo&, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event)
{
    std::lock_guard<std::mutex> lock(mutex_);
    current_acceleration_ptr_ = std::make_shared<ACRT::geometry_msgs::msg::AccelWithCovarianceStamped>(*event);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initAccelerationSub()
{
    return Obstacle_stop_plannerBase::initAccelerationSub();
}




}
