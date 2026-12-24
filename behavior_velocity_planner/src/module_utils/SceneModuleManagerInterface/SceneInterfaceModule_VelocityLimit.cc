#include "SceneInterfaceModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubVelLimitState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubVelLimit()
{
    auto ret = SceneInterfaceModuleBase::initPubVelLimit();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::VelocityLimit::allocate(&m_pub_vel_limitProvider);
    m_pub_vel_limitProvider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::VelocityLimit::free(event, &m_pub_vel_limitProvider);
#endif

    return ret;
}

void SceneInterfaceModule::publishVelLimit(ACRT::tier4_planning_msgs::msg::VelocityLimit & event)
{
    m_pub_vel_limitProvider.sendEvent(&event);
}


}
}