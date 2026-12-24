#include "TrafficLightStateModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void TrafficLightStateModule::onPubTlStateState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    TrafficLightStateModuleBase::onPubTlStateState(ctx, state);
}


//It will be called when the body context is initialized
bool TrafficLightStateModule::initPubTlState()
{
    auto ret = TrafficLightStateModuleBase::initPubTlState();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignal::allocate(&m_pub_tl_stateProvider);
    m_pub_tl_stateProvider.sendEvent(event);
    ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignal::free(event, &m_pub_tl_stateProvider);
#endif

    return ret;
}

void TrafficLightStateModule::publishTrafficLightState(const AC_ROS::autoware_auto_perception_msgs::msg::LookingTrafficSignal & tl_state)
{
    ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignal pub_msg_;
    pub_msg_.header = tl_state.header;
    pub_msg_.is_module_running = tl_state.is_module_running;
    pub_msg_.perception = tl_state.perception;
    pub_msg_.external = tl_state.external;
    pub_msg_.result = tl_state.result;
    m_pub_tl_stateProvider.sendEvent(&pub_msg_);
}


}
}