#include "RTCInterface.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace rtc_interface
{

//It will be called when the state of the service is changed
void RTCInterface::onCooperatestatuspubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    RTCInterfaceBase::onCooperatestatuspubState(ctx, state);
}


//It will be called when the body context is initialized
bool RTCInterface::initCooperatestatuspub(const std::string & name)
{
    auto ret = RTCInterfaceBase::initCooperatestatuspub(name);

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_rtc_msgs::msg::CooperateStatusArray::allocate(&m_cooperateStatusPubProvider);
    m_cooperateStatusPubProvider.sendEvent(event);
    ACRT::tier4_rtc_msgs::msg::CooperateStatusArray::free(event, &m_cooperateStatusPubProvider);
#endif

    return ret;
}




}
}