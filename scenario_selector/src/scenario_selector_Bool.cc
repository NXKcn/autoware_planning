#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onParkingcompletedsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onParkingcompletedsubState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onParkingcompletedsubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::std_msgs::msg::Bool> sub_msg_ 
        = std::make_shared<AC_ROS::std_msgs::msg::Bool>();
    sub_msg_->data = event->data;
    onParkingState(sub_msg_);
}


//It will be called when the body context is initialized
bool Scenario_selector::initParkingcompletedsub()
{
    return Scenario_selectorBase::initParkingcompletedsub();
}


//It will be called when the state of the service is changed
void Scenario_selector::onIsinlanepubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onIsinlanepubState(ctx, state);
}


//It will be called when the body context is initialized
bool Scenario_selector::initIsinlanepub()
{
    auto ret = Scenario_selectorBase::initIsinlanepub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::std_msgs::msg::Bool::allocate(&m_isInLanePubProvider);
    m_isInLanePubProvider.sendEvent(event);
    ACRT::std_msgs::msg::Bool::free(event, &m_isInLanePubProvider);
#endif

    return ret;
}


}
}