#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onStopReasonDiagPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onStopReasonDiagPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initStopReasonDiagPub()
{
    auto ret = Behavior_velocity_plannerBase::initStopReasonDiagPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::diagnostic_msgs::msg::DiagnosticStatus::allocate(m_stop_reason_diag_pubProvider.get());
    m_stop_reason_diag_pubProvider->sendEvent(event);
    ACRT::diagnostic_msgs::msg::DiagnosticStatus::free(event, m_stop_reason_diag_pubProvider.get());
#endif

    return ret;
}

void Behavior_velocity_planner::publishStopReasonDiagMsg(const AC_ROS::diagnostic_msgs::msg::DiagnosticStatus & msg)
{
    auto event = ACRT::diagnostic_msgs::msg::DiagnosticStatus::allocate(m_stop_reason_diag_pubProvider.get());
    event->level = msg.level;
    event->name = msg.name;
    event->message = msg.message;
    event->hardware_id = msg.hardware_id;
    event->values = msg.values;
    m_stop_reason_diag_pubProvider->sendEvent(event);
    ACRT::diagnostic_msgs::msg::DiagnosticStatus::free(event, m_stop_reason_diag_pubProvider.get());
}

}
}