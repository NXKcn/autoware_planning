#include "behavior_path_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace behavior_path_planner_
{

//It will be called when the state of the service is changed
void Behavior_path_planner::onPathoptimizerpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_path_plannerBase::onPathoptimizerpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_path_planner::initPathoptimizerpub()
{
    auto ret = Behavior_path_plannerBase::initPathoptimizerpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_planning_msgs::msg::Path::allocate(&m_pathOptimizerPubProvider);
    m_pathOptimizerPubProvider.sendEvent(event);
    ACRT::autoware_planning_msgs::msg::Path::free(event, &m_pathOptimizerPubProvider);
#endif

    return ret;
}


}
}
