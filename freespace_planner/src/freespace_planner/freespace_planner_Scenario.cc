#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onScenarioSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onScenarioSubState(ctx, state);
}


//It will be called when the message of the service is received
void Freespace_planner::onScenarioSubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario* event)
{
    //TODO: you need to process this message
    // std::cout << "onScenarioSubEvent" << std::endl;
    std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::Scenario> sub_msg_ 
        = std::make_shared<AC_ROS::tier4_planning_msgs::msg::Scenario>();
    sub_msg_->current_scenario = event->current_scenario;
    sub_msg_->activating_scenarios = event->activating_scenarios;
    onScenario(sub_msg_);
}


//It will be called when the body context is initialized
bool Freespace_planner::initScenarioSub()
{
    return Freespace_plannerBase::initScenarioSub();
}




}
}