#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onScenariosubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onScenariosubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onScenariosubEvent(const core::ContextInfo&, const ACRT::tier4_planning_msgs::msg::Scenario* event)
{
    //TODO: you need to process this message
    // std::cout << " Costmap_generator::onScenariosubEvent " << std::endl;
    std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::Scenario> sub_msg = 
        std::make_shared<AC_ROS::tier4_planning_msgs::msg::Scenario>();
    sub_msg->current_scenario = event->current_scenario;
    sub_msg->activating_scenarios = event->activating_scenarios;
    onScenario(sub_msg);
}


//It will be called when the body context is initialized
bool Costmap_generator::initScenariosub()
{
    return Costmap_generatorBase::initScenariosub();
}




}
}