#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubVehicleOdometryState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubVehicleOdometryState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubVehicleOdometryEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::Odometry* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);

    auto current_velocity = std::make_shared<AC_ROS::geometry_msgs::msg::TwistStamped>();
    current_velocity->header = event->header;
    current_velocity->twist = event->twist.twist;
    planner_data_.current_velocity = current_velocity;

    // Add velocity to buffer
    planner_data_.velocity_buffer.push_front(*current_velocity);
    const auto now = migration_utils::getTimeStampNow();
    while (!planner_data_.velocity_buffer.empty()) {
        // Check oldest data time
        const auto & s = planner_data_.velocity_buffer.back().header.stamp;
        const auto time_diff = migration_utils::getSecFromDuration(migration_utils::getDuration(now, s));

        // Finish when oldest data is newer than threshold
        if (time_diff <= PlannerData::velocity_buffer_time_sec && time_diff >= 0.0) {
        break;
        }

        // Remove old data
        planner_data_.velocity_buffer.pop_back();
    }
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubVehicleOdometry()
{
    return Behavior_velocity_plannerBase::initSubVehicleOdometry();
}




}
}