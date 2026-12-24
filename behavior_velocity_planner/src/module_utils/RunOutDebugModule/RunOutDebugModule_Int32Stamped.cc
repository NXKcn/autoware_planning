#include "RunOutDebugModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void RunOutDebugModule::onPubAccelReasonState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    RunOutDebugModuleBase::onPubAccelReasonState(ctx, state);
}


//It will be called when the body context is initialized
bool RunOutDebugModule::initPubAccelReason()
{
    auto ret = RunOutDebugModuleBase::initPubAccelReason();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_debug_msgs::msg::Int32Stamped::allocate(&m_pub_accel_reasonProvider);
    m_pub_accel_reasonProvider.sendEvent(event);
    ACRT::tier4_debug_msgs::msg::Int32Stamped::free(event, &m_pub_accel_reasonProvider);
#endif

    return ret;
}

void RunOutDebugModule::publishAccelReason(const AC_ROS::tier4_debug_msgs::msg::Int32Stamped & accel_reason)
{
    ACRT::tier4_debug_msgs::msg::Int32Stamped pub_msg_;
    pub_msg_.stamp = accel_reason.stamp;
    pub_msg_.data = accel_reason.data;
    m_pub_accel_reasonProvider.sendEvent(&pub_msg_);
}


}
}