#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onPoseinmappubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onPoseinmappubState(ctx, state);
}


//It will be called when the body context is initialized
bool Scenario_selector::initPoseinmappub()
{
    auto ret = Scenario_selectorBase::initPoseinmappub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::kq_msgs::msg::PoseInMap::allocate(&m_poseInMapPubProvider);
    m_poseInMapPubProvider.sendEvent(event);
    ACRT::kq_msgs::msg::PoseInMap::free(event, &m_poseInMapPubProvider);
#endif

    return ret;
}




}
}