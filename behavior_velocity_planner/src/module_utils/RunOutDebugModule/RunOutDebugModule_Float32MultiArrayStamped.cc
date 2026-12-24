#include "RunOutDebugModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void RunOutDebugModule::onPubDebugValuesState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    RunOutDebugModuleBase::onPubDebugValuesState(ctx, state);
}


//It will be called when the body context is initialized
bool RunOutDebugModule::initPubDebugValues()
{
    auto ret = RunOutDebugModuleBase::initPubDebugValues();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped::allocate(&m_pub_debug_valuesProvider);
    m_pub_debug_valuesProvider.sendEvent(event);
    ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped::free(event, &m_pub_debug_valuesProvider);
#endif

    return ret;
}

void RunOutDebugModule::publishDebugValue(const AC_ROS::tier4_debug_msgs::msg::Float32MultiArrayStamped & debug_msg)
{
    ACRT::tier4_debug_msgs::msg::Float32MultiArrayStamped pub_msg_;
    pub_msg_.stamp = debug_msg.stamp;
    pub_msg_.layout = debug_msg.layout;
    pub_msg_.data = debug_msg.data;
    m_pub_debug_valuesProvider.sendEvent(&pub_msg_);
}

}
}