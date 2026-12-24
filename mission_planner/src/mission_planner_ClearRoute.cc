#include "mission_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

using namespace AC_ROS::autoware_adapi_v1_msgs::msg;

namespace planning
{
namespace mission_planner
{

//It will be called when the state of the service(autoware_adapi_v1_msgs::srv::ClearRouteCallee) is changed
void Mission_planner::onSrvclearrouteState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onSrvclearrouteState(ctx, state);
}


//It will be called when the caller calls this method(autoware_adapi_v1_msgs::srv::ClearRouteCallee)
void Mission_planner::onCallMethodSrvclearroute(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams* param)
{
    //TODO: you need to process this message
    // remap --> void Mission_planner::on_clear_route(...)
    // ACRT::autoware_adapi_v1_msgs::srv::ClearRouteReturn responses;
    // change_route();
    // change_state(RouteState_Constants::UNSET);
    // responses.status.success = true;
    // auto r = m_srvClearRouteCallee.reply(callRef,acfw::cm::Result::OK,&responses);
}


//It will be called when the body context is initialized
bool Mission_planner::initSrvclearroute()
{
    return Mission_plannerBase::initSrvclearroute();
}

//It will be called when the state of the service(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller) is changed
void Mission_planner::onClearroutecliState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Mission_plannerBase::onClearroutecliState(ctx, state);
    if (acfw::cm::Service::State::STARTED == m_clearRouteCliCaller.getState()) {
        ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams req_;
        sleep(1);
        auto result = (int)m_clearRouteCliCaller.call(&req_, std::chrono::seconds(3), 
            utils::FunctionBuilder(&Mission_planner::onCallMethodClearroutecliReply, *this));
    }
}


//It will be called when the calling method(ACRT::autoware_adapi_v1_msgs::srv::ClearRouteCaller) returns
void Mission_planner::onCallMethodClearroutecliReply(const core::ContextInfo&, acfw::cm::Result result, const ACRT::autoware_adapi_v1_msgs::srv::ClearRouteReturn* reply)
{
    //TODO: you need to process this message
    if (result == acfw::cm::Result::OK)
    {
        bool res = reply->status.success;
        if (res)
        {
            InfoLog("clear route success");
        }
        else
        {
            ErrorLog("clear route failed");
        }
    }
}


//It will be called when the body context is initialized
bool Mission_planner::initClearroutecli()
{
    auto ret = Mission_plannerBase::initClearroutecli();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the param_1 as need
#ifdef __EXAMPLE__
    auto param_1 = ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams::allocate(&m_clearRouteCliCaller);
    m_clearRouteCliCaller.call(param_1, std::chrono::seconds(3), utils::FunctionBuilder(&Mission_planner::onCallMethodClearroutecliReply, *this));
    ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams::free(param_1, &m_clearRouteCliCaller);
#endif

    return ret;
}


}
}
