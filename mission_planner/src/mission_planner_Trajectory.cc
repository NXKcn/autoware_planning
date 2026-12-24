#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onScenarioTrajectorySubscriberState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onScenarioTrajectorySubscriberState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onScenarioTrajectorySubscriberEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    //TODO: you need to process this message
    current_scenario_trajectory_ = std::make_shared<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory>();
    current_scenario_trajectory_->header = event->header;
    current_scenario_trajectory_->points = event->points;
}


//It will be called when the body context is initialized
bool Mission_planner::initScenarioTrajectorySubscriber()
{
    return Mission_plannerBase::initScenarioTrajectorySubscriber();
}




}
}