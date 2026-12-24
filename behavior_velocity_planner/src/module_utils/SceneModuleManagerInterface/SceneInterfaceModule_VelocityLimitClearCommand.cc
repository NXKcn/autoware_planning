#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubClearVelLimitState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubClearVelLimitState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubClearVelLimit()
{
    auto ret = SceneInterfaceModuleBase::initPubClearVelLimit();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::allocate(m_pub_clear_vel_limitProvider.get());
    m_pub_clear_vel_limitProvider->sendEvent(event);
    ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::free(event, m_pub_clear_vel_limitProvider.get());
#endif

    return ret;
}

void SceneInterfaceModule::publishClearVelLimit(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand & event)
{
    m_pub_clear_vel_limitProvider.sendEvent(&event);
}


}
}