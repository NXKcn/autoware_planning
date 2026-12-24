#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onScenariosubState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_path_planner::onScenariosubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario* event)
{
    // std::cout << " onScenariosubEvent !!! " << event->current_scenario << std::endl;
    //TODO: you need to process this message
    current_scenario_->current_scenario = event->current_scenario;
    current_scenario_->activating_scenarios = event->activating_scenarios;
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initScenariosub()
{
    return Behavior_path_plannerBase::initScenariosub();
}




}
}
