#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service(ACRT::operation_msgs::srv::EngageCaller) is changed
void Freespace_planner::onClientEngageState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onClientEngageState(ctx, state);
}


//It will be called when the calling method(ACRT::operation_msgs::srv::EngageCaller) returns
void Freespace_planner::onCallMethodClientEngageReply(const core::ContextInfo&, acfw::cm::Result result, const ACRT::operation_msgs::srv::EngageReturn* reply)
{
    //TODO: you need to process this message
}


//It will be called when the body context is initialized
bool Freespace_planner::initClientEngage()
{
    auto ret = Freespace_plannerBase::initClientEngage();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the param_1 as need
#ifdef __EXAMPLE__
    auto param_1 = ACRT::operation_msgs::srv::EngageParams::allocate(&m_client_engage_Caller);
    m_client_engage_Caller.call(param_1, std::chrono::seconds(3), utils::FunctionBuilder(&Freespace_planner::onCallMethodClientEngageReply, *this));
    ACRT::operation_msgs::srv::EngageParams::free(param_1, &m_client_engage_Caller);
#endif

    return ret;
}




}
}