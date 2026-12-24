#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onScenariopubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onScenariopubState(ctx, state);
}


//It will be called when the body context is initialized
bool Scenario_selector::initScenariopub()
{
    auto ret = Scenario_selectorBase::initScenariopub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::Scenario::allocate(&m_scenarioPubProvider);
    m_scenarioPubProvider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::Scenario::free(event, &m_scenarioPubProvider);
#endif

    return ret;
}




}
}