#include "surround_obstacle_checker.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace surround_obstacle_checker
{

//It will be called when the state of the service is changed
void Surround_obstacle_checker::onNoStartReasonPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Surround_obstacle_checkerBase::onNoStartReasonPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Surround_obstacle_checker::initNoStartReasonPub()
{
    auto ret = Surround_obstacle_checkerBase::initNoStartReasonPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::diagnostic_msgs::msg::DiagnosticStatus::allocate(&m_no_start_reason_pubProvider);
    m_no_start_reason_pubProvider.sendEvent(event);
    ACRT::diagnostic_msgs::msg::DiagnosticStatus::free(event, &m_no_start_reason_pubProvider);
#endif

    return ret;
}




}
