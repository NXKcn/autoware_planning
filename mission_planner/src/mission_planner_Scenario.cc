#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onScenariosubState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onScenariosubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario* event)
{
    //TODO: you need to process this message
    current_scenario_ = std::make_shared<AC_ROS::tier4_planning_msgs::msg::Scenario>();
    current_scenario_->current_scenario = event->current_scenario;
    current_scenario_->activating_scenarios = event->activating_scenarios;
}


//It will be called when the body context is initialized
bool Mission_planner::initScenariosub()
{
    return Mission_plannerBase::initScenariosub();
}




}
}