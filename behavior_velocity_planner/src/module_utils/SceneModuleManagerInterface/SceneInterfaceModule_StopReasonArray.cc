#include "SceneInterfaceModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubStopReasonState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubStopReasonState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubStopReason()
{
    auto ret = SceneInterfaceModuleBase::initPubStopReason();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::StopReasonArray::allocate(&m_pub_stop_reasonProvider);
    m_pub_stop_reasonProvider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::StopReasonArray::free(event, &m_pub_stop_reasonProvider);
#endif

    return ret;
}

void SceneInterfaceModule::publishStopReason(const AC_ROS::tier4_planning_msgs::msg::StopReasonArray & stop_reason_array)
{
    ACRT::tier4_planning_msgs::msg::StopReasonArray pub_msg_;
    pub_msg_.header = stop_reason_array.header;
    pub_msg_.stop_reasons = stop_reason_array.stop_reasons;
    m_pub_stop_reasonProvider.sendEvent(&pub_msg_);
}


}
}