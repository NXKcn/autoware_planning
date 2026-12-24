#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service is changed
void Mission_planner::onRoutelengthpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onRoutelengthpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Mission_planner::initRoutelengthpub()
{
    auto ret = Mission_plannerBase::initRoutelengthpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::std_msgs::msg::Float64::allocate(&m_routeLengthPubProvider);
    m_routeLengthPubProvider.sendEvent(event);
    ACRT::std_msgs::msg::Float64::free(event, &m_routeLengthPubProvider);
#endif

    return ret;
}

//It will be called when the state of the service is changed
void Mission_planner::onSubUniformCompactionState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onSubUniformCompactionState(ctx, state);
}


//It will be called when the message of the service is received
void Mission_planner::onSubUniformCompactionEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Float64* event)
{
    //TODO: you need to process this message
    AC_ROS::std_msgs::msg::Float64 sub_msg_;
    sub_msg_.data = event->data;
    on_uniform_compaction(&sub_msg_);
}


//It will be called when the body context is initialized
bool Mission_planner::initSubUniformCompaction()
{
    return Mission_plannerBase::initSubUniformCompaction();
}


}
}