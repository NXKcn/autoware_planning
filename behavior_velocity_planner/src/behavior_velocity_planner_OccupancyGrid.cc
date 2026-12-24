#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubOccupancyGridState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubOccupancyGridState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubOccupancyGridEvent(const core::ContextInfo&, const ACRT::nav_msgs::msg::OccupancyGrid* event)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    auto occupancy_grid = std::make_shared<AC_ROS::nav_msgs::msg::OccupancyGrid>();
    occupancy_grid->header = event->header;
    occupancy_grid->info = event->info;
    occupancy_grid->data = event->data;
    planner_data_.occupancy_grid = std::move(occupancy_grid);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubOccupancyGrid()
{
    return Behavior_velocity_plannerBase::initSubOccupancyGrid();
}




}
}